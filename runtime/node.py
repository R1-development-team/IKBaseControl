"""ROS 2（Foxy）のノード: シーケンス（run_g1）をノードから動かす。

ロボットへの指令と状態の受信は、これまでどおり unitree_sdk2py の DDS（rt/arm_sdk、rt/lowstate）で行う。
カメラと tf の購読はこのノードに付ける。

トピックとサービス（ノード名は既定で ik_base_control）:
- `~/command`（std_msgs/String、購読）: 動かす工程。run_g1 の引数と同じ書き方。
      "until approach" / "only lift" / "check until return" / "until lift dummy"
      （"check" は --check-ik、"offline" は --offline、"dummy" は --dummy-box）
- `~/status`（std_msgs/String、配信）: JSON。state は idle / running / waiting / done / failed。
      waiting のときは prompt に操作者への確認の文が入る。
- `~/continue`（std_srvs/Trigger）: 確認に「はい」と答える（CLI の Enter）。
- `~/cancel`（std_srvs/Trigger）: 確認に「いいえ」と答える（CLI の Ctrl-C）。
      開始前なら中止、箱を持ったまま止まったときなら「吸着したまま止める」。

パラメータ:
- `config`: config/sequence.yaml のパス（空なら既定）
- `run`: 起動したらすぐ動かす工程（`~/command` と同じ書き方。空なら待つ）
- `dummy_box`: true なら、どの command にも --dummy-box を付ける

実行中の確認（非常停止を手元に置いて開始、箱を下ろす、arm_sdk を手放す）は、CLI と同じ順で ~/status に出し、
~/continue か ~/cancel が呼ばれるまで待つ。シーケンスは別スレッドで動き、ノードは MultiThreadedExecutor で回す。
"""
import json
import sys
import threading

STAGE_WORDS = ("until", "only")


def as_text(value):
    """launch から渡すと、空文字は None に、'false' は bool になることがある。どちらでも文字にそろえる。"""
    return "" if value is None else str(value)


def as_bool(value):
    return value is True or str(value).strip().lower() in ("true", "1", "yes")


def parse_command(text, dummy=False):
    """'until approach dummy' → run_g1 の引数の列。"""
    words = text.split()
    argv, i = [], 0
    while i < len(words):
        w = words[i]
        if w in STAGE_WORDS and i + 1 < len(words):
            argv += ["--" + w, words[i + 1]]
            i += 2
            continue
        flag = {"check": "--check-ik", "offline": "--offline", "dummy": "--dummy-box"}.get(w)
        if flag is None:
            raise ValueError("command が読めない: %r（例: 'until approach'、'check until return'）" % w)
        argv.append(flag)
        i += 1
    if not any(a in ("--until", "--only") for a in argv):
        raise ValueError("command に until <工程> か only <工程> がない: %r" % text)
    if dummy and "--dummy-box" not in argv:
        argv.append("--dummy-box")
    return argv


class Prompt:
    """操作者の確認を、サービスで答えられるようにする（CLI の input の代わり）。"""

    def __init__(self, publish):
        self._publish = publish
        self._cv = threading.Condition()
        self._answer = None
        self.text = None

    def __call__(self, text=""):
        with self._cv:
            self.text, self._answer = text, None
            self._publish()
            self._cv.wait_for(lambda: self._answer is not None)
            answer, self.text = self._answer, None
        self._publish()
        if not answer:
            raise KeyboardInterrupt
        return ""

    def answer(self, yes):
        with self._cv:
            if self.text is None:
                return False
            self._answer = yes
            self._cv.notify_all()
            return True


def main(args=None):
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    from .run_g1 import main as run_g1

    class SequenceNode(Node):
        def __init__(self):
            super().__init__("ik_base_control")
            self.declare_parameter("config", "")
            self.declare_parameter("run", "")
            self.declare_parameter("dummy_box", False)
            self._status = self.create_publisher(String, "~/status", 10)
            self.create_subscription(String, "~/command", self._command, 10)
            self.create_service(Trigger, "~/continue", lambda req, res: self._answer(True, res))
            self.create_service(Trigger, "~/cancel", lambda req, res: self._answer(False, res))
            self.prompt = Prompt(self.publish_status)
            self.state, self.command, self.message = "idle", "", ""
            self._lock = threading.Lock()
            self._worker = None
            self.create_timer(1.0, self.publish_status)
            first = as_text(self.get_parameter("run").value)
            if first:
                self.start(first)

        def publish_status(self):
            msg = String()
            msg.data = json.dumps(dict(state="waiting" if self.prompt.text else self.state, command=self.command,
                                       prompt=self.prompt.text or "", message=self.message), ensure_ascii=False)
            self._status.publish(msg)

        def _answer(self, yes, res):
            res.success = self.prompt.answer(yes)
            res.message = "" if res.success else "確認を待っていない"
            return res

        def _command(self, msg):
            self.start(msg.data)

        def start(self, text):
            with self._lock:
                if self._worker is not None and self._worker.is_alive():
                    self.get_logger().warn("実行中なので無視する: %s" % text)
                    return
                try:
                    argv = parse_command(text, as_bool(self.get_parameter("dummy_box").value))
                except ValueError as exc:
                    self.get_logger().error(str(exc))
                    return
                config = as_text(self.get_parameter("config").value)
                if config:
                    argv = ["--config", config] + argv
                self.state, self.command, self.message = "running", text, ""
                self.get_logger().info("開始: %s" % " ".join(argv))
                self._worker = threading.Thread(target=self._run, args=(argv,), daemon=True)
                self._worker.start()
            self.publish_status()

        def _run(self, argv):
            try:
                rc = run_g1(argv, confirm=self.prompt, ros_node=self)
                self.state, self.message = ("done", "") if rc == 0 else ("failed", "rc=%d（ログを参照）" % rc)
            except SystemExit as exc:  # argparse の誤り
                self.state, self.message = "failed", "引数が読めない（%s）" % exc
            except Exception as exc:
                self.state, self.message = "failed", str(exc)
            self.get_logger().info("終了: %s %s" % (self.state, self.message))
            self.publish_status()

    rclpy.init(args=args)
    node = SequenceNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        node.prompt.answer(False)  # 確認を待っていれば「いいえ」で抜ける
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
