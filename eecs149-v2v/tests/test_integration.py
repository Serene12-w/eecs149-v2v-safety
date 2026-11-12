import pytest
import json
import subprocess
import sys
import time
from pathlib import Path
from v2v.demo import run_demo
from v2v.transport import UdpReceiver


@pytest.mark.parametrize("scenario", ["crossing", "safe", "standing"])
def test_separate_process_udp_end_to_end(scenario):
    history = run_demo(scenario)
    assert all(row["data_valid"] for row in history)
    assert all(row["rejected_packets"] == 0 for row in history)
    if scenario == "safe":
        assert all(row["risk"] == "LOW" for row in history)
        assert history[-1]["robot"]["fsm_state"] == "NORMAL"
        assert history[-1]["robot"]["x"] > 8
    else:
        assert any(row["risk"] == "HIGH" and row["robot"]["fsm_state"] == "STOP" for row in history)
        assert history[-1]["robot"]["x"] > 0
        assert history[-1]["robot"]["fsm_state"] == "NORMAL"
    # Verify actual physical separation throughout the deterministic simulation.
    assert min(((row["robot"]["x"]-o["x"])**2 + (row["robot"]["y"]-o["y"])**2)**.5
               for row in history for o in row["observations"]) > .65


def test_delay_and_stale_fail_safe():
    delayed = run_demo("crossing", duration=2, delay=.2)
    assert not delayed[0]["data_valid"]
    assert any(row["data_valid"] for row in delayed)
    stale = run_demo("safe", duration=2, delay=.8)
    assert all(row["robot"]["fsm_state"] == "STOP" for row in stale)
    assert stale[-1]["rejected_packets"] > 0


def test_deterministic_replay():
    assert run_demo("crossing", duration=2) == run_demo("crossing", duration=2)


def test_manual_cli_processes(tmp_path):
    reservation = UdpReceiver(port=0)
    port = reservation.port
    reservation.close()
    epoch = str(time.time()+2)
    log = tmp_path / "manual.json"
    root = Path(__file__).resolve().parents[1]
    common = ["--epoch", epoch, "--port", str(port), "--duration", "3", "--session", "cli-test"]
    receiver = subprocess.Popen([sys.executable, "-m", "v2v", "receiver", *common,
                                 "--headless", "--log", str(log)], cwd=root,
                                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    sender = subprocess.Popen([sys.executable, "-m", "v2v", "sender", *common,
                               "--scenario", "safe"], cwd=root,
                              stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        sender_out = sender.communicate(timeout=15)
        receiver_out = receiver.communicate(timeout=15)
        assert sender.returncode == 0, sender_out
        assert receiver.returncode == 0, receiver_out
        rows = json.loads(log.read_text())
        assert rows[-1]["robot"]["fsm_state"] == "NORMAL"
        assert rows[-1]["rejected_packets"] == 0
    finally:
        for process in (sender, receiver):
            if process.poll() is None:
                process.kill()
                process.wait()
