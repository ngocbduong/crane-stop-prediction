"""Record crane signals over OPC UA for the stop-prediction test. Read only.

    pip install "asyncua>=3"
    python log_crane.py opc.tcp://HOST:PORT out.csv --period 50 --seconds 600

Writes one row per change: source time (UTC), signal, value. The server decides
the real sampling period; the measured one is printed at the end. Ctrl+C stops early.
Use --prefix if the node names start differently on your server, for example
"ns=7;s=SCF.PLC.DX_Custom_V." (the public data set) or "ns=5;s=DX_Custom_V.".
"""
import argparse
import asyncio
import csv
from statistics import median

from asyncua import Client, ua

SIGNALS = [f"Status.{axis}.{name}" for axis in ("Bridge", "Trolley", "Hoist") for name in (
    "ControlSignals.Direction1_Request", "ControlSignals.Direction2_Request", "ControlSignals.SpeedRequest",
    "ControlSignals.SpeedFeedback_mmin", "Position.Position_mm")]
SIGNALS += ["Status.Bridge.RopeAngle.Angle_rad", "Status.Trolley.RopeAngle.Angle_rad", "Status.Hoist.Load.Load_t",
            "RadioSelection.SwayControl", "RadioSelection.SwayControl_SlingLength_mm",
            "RadioSelection.MicroSpeed", "RadioSelection.Inching"]


class Recorder:
    def __init__(self, writer, names):
        self.writer, self.names, self.rows = writer, names, 0
        self.last, self.gaps = {}, []

    def datachange_notification(self, node, value, data):
        item = data.monitored_item.Value
        stamp = item.SourceTimestamp or item.ServerTimestamp
        self.writer.writerow([stamp.isoformat() if stamp else "", self.names[node.nodeid], value])
        self.rows += 1
        signal = self.names[node.nodeid]
        if stamp and signal in self.last:
            self.gaps.append((stamp - self.last[signal]).total_seconds() * 1000)
        self.last[signal] = stamp


async def record(url, path, prefix, period, seconds):
    async with Client(url) as client:
        names = {}
        for signal in SIGNALS:
            node = client.get_node(ua.NodeId.from_string(prefix + signal))
            try:
                await node.read_value()
                names[node.nodeid] = signal
            except Exception as error:
                print(f"skipped {signal}: {error}")
        if not names:
            raise SystemExit("No signal could be read; check --prefix.")
        with open(path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["time", "signal", "value"])
            recorder = Recorder(writer, names)
            sub = await client.create_subscription(period, recorder)
            # queue several samples per publish so that fast sampling loses nothing
            results = await sub.subscribe_data_change_many(
                [client.get_node(n) for n in names], queuesize=100, sampling_interval=period)
            for signal, result in zip(names.values(), results):
                if isinstance(result, Exception):
                    print(f"not recorded {signal}: {result}")
            print(f"recording {len(names)} signals, asked for {period:g} ms")
            try:
                await asyncio.sleep(seconds)
            finally:
                await sub.delete()
                print(f"{recorder.rows} rows written to {path}")
                if recorder.gaps:
                    print(f"median time between changes of a signal: {median(recorder.gaps):.0f} ms")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("url")
    p.add_argument("output")
    p.add_argument("--prefix", default="ns=5;s=DX_Custom_V.")
    p.add_argument("--period", type=float, default=50, help="sampling period, ms")
    p.add_argument("--seconds", type=float, default=600)
    a = p.parse_args()
    try:
        asyncio.run(record(a.url, a.output, a.prefix, a.period, a.seconds))
    except KeyboardInterrupt:
        pass
