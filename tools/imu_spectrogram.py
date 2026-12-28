"""Live spectrogram of one IMU axis from a sensor_msgs/Imu topic.

Assumes samples are evenly spaced at FS Hz and ignores message timestamps.

"""
import argparse
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

AXES = {
    "gx": lambda m: m.angular_velocity.x,
    "gy": lambda m: m.angular_velocity.y,
    "gz": lambda m: m.angular_velocity.z,
    "ax": lambda m: m.linear_acceleration.x,
    "ay": lambda m: m.linear_acceleration.y,
    "az": lambda m: m.linear_acceleration.z,
}

class Spectrogram(Node):
    def __init__(self, topic, axis, nfft, hop, hist):
        super().__init__("imu_spectrogram")
        self.get_value = AXES[axis]
        self.nfft, self.hop = nfft, hop
        self.buf = deque(maxlen=nfft)
        self.since_last = 0
        self.window = np.hanning(nfft)
        self.img = np.full((nfft // 2 + 1, hist), -100.0)
        self.create_subscription(Imu, topic, self.on_imu, qos_profile_sensor_data)

    def on_imu(self, msg):
        self.buf.append(self.get_value(msg))
        self.since_last += 1
        if len(self.buf) == self.nfft and self.since_last >= self.hop:
            self.since_last = 0
            x = np.asarray(self.buf)
            x = (x - x.mean()) * self.window
            power_db = 20 * np.log10(np.abs(np.fft.rfft(x)) + 1e-9)
            self.img = np.roll(self.img, -1, axis=1)
            self.img[:, -1] = power_db


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--topic", default="/imu")
    p.add_argument("--axis", default="gx", choices=AXES)
    p.add_argument("--fs", type=float, default=1000.0, help="sample rate in Hz")
    p.add_argument("--nfft", type=int, default=256, help="FFT window length in samples")
    p.add_argument("--hop", type=int, default=64, help="samples between columns")
    p.add_argument("--hist", type=int, default=200, help="columns shown")
    p.add_argument("--cmap", default="inferno", help="matplotlib colormap (inferno, magma, viridis, turbo, ...)")
    p.add_argument("--vmin", type=float, default=None, help="fixed colour floor in dB (default: auto)")
    p.add_argument("--vmax", type=float, default=None, help="fixed colour ceiling in dB (default: auto)")
    args = p.parse_args()

    rclpy.init()
    node = Spectrogram(args.topic, args.axis, args.nfft, args.hop, args.hist)

    plt.ion()
    fig, ax = plt.subplots()
    im = ax.imshow(node.img, origin="lower", aspect="auto",
                   extent=[0, args.hist, 0, args.fs / 2], cmap=args.cmap,
                   interpolation="nearest", vmin=-100, vmax=0)
    ax.set_title(f"{args.topic} [{args.axis}]")
    ax.set_xlabel(f"time (columns of {args.hop} samples)")
    ax.set_ylabel("f (Hz)")
    fig.colorbar(im, label="dB")

    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            for _ in range(500):  # drain the backlog between redraws
                rclpy.spin_once(node, timeout_sec=0.0)
            im.set_data(node.img)
            filled = node.img[node.img > -100]
            if filled.size:
                # auto-scale to the data unless a fixed range was given
                lo = args.vmin if args.vmin is not None else np.percentile(filled, 5)
                hi = args.vmax if args.vmax is not None else np.percentile(filled, 99.5)
                im.set_clim(lo, max(hi, lo + 1))
            plt.pause(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
