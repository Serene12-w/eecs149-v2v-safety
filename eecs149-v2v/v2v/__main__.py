import argparse
import json
from pathlib import Path
import time
from .demo import run_demo
from .perception import MockRadar
from .protocol import Message, encode
from .transport import UdpReceiver, UdpSender
from .runtime import VehicleB


def positive(value):
    result = float(value)
    if not 0 < result < float("inf"):
        raise argparse.ArgumentTypeError("Must be positive and finite")
    return result


def main():
    parser = argparse.ArgumentParser(description="Hardware-free V2V prototype")
    parser.add_argument("mode", choices=("demo", "sender", "receiver"))
    parser.add_argument("--scenario", choices=MockRadar.scenarios, default="crossing")
    parser.add_argument("--duration", type=positive, default=12.0)
    parser.add_argument("--dt", type=positive, default=0.1)
    parser.add_argument("--delay", type=float, default=0.0, help="Simulated network latency in seconds")
    parser.add_argument("--port", type=int, default=5005)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--session", default="manual-demo")
    parser.add_argument("--epoch", type=float, help="Shared Unix start time; required for manual processes")
    parser.add_argument("--log", default="artifacts/run.json")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--snapshot", help="Save a PNG instead of opening a window")
    args = parser.parse_args()
    if not 0 <= args.delay < float("inf"):
        parser.error("Delay must be nonnegative and finite")
    if args.mode == "demo":
        history = run_demo(args.scenario, args.duration, args.dt, args.delay)
    else:
        if args.epoch is None:
            parser.error("Manual sender/receiver require the same --epoch")
        transport = UdpSender(args.host, args.port) if args.mode == "sender" else UdpReceiver(args.host, args.port)
        history, pending = [], []
        radar, vehicle = MockRadar(args.scenario), VehicleB(args.session)
        try:
            for i in range(round(args.duration/args.dt)):
                now = round(i*args.dt, 12)
                # Receiver ticks half a step later, with the same logical timestamp.
                target = args.epoch+now+(args.dt/2 if args.mode == "receiver" else 0)
                time.sleep(max(0.0, target-time.time()))
                if args.mode == "sender":
                    pending.append((now+args.delay, encode(Message(args.session, i, now, radar.observe(now)))))
                    for due, payload in pending:
                        if due <= now+1e-9:
                            transport.send(payload)
                    pending = [(due, p) for due, p in pending if due > now+1e-9]
                else:
                    history.append(vehicle.tick(transport.drain(), args.dt))
        finally:
            transport.close()
        if args.mode == "sender":
            return
    Path(args.log).parent.mkdir(parents=True, exist_ok=True)
    Path(args.log).write_text(json.dumps(history, allow_nan=False), encoding="utf-8")
    states = sorted({row["robot"]["fsm_state"] for row in history})
    print(f"{len(history)} ticks; states={states}; final x={history[-1]['robot']['x']:.2f}m; log={args.log}")
    if args.snapshot or not args.headless:
        from .visualization import visualize
        if args.snapshot:
            Path(args.snapshot).parent.mkdir(parents=True, exist_ok=True)
        visualize(history, args.snapshot)


if __name__ == "__main__":
    main()
