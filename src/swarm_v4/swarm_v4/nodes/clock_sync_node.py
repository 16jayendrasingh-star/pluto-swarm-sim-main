#!/usr/bin/env python3
"""GCS <-> drone clock synchronisation ROS 2 node.

WHAT THIS FILE DOES:
  Before the swarm may arm, the ground control station (GCS) synchronises its clock with every
  drone. This node runs that exchange, keeps it fresh during the mission, and tells the rest of
  the GCS the result.

HOW IT WORKS:
  1. It publishes a probe {seq, gcs_send_s} on /swarm/time_sync/probe.
  2. Every drone answers on /swarm/<id>/time_sync/reply with {seq, drone_time_s}: its own clock
     reading. (In simulation v4_plant_node plays the drones.)
  3. Each reply becomes one probe for state_layer.clock_sync.SwarmClockSync, which estimates the
     per-drone clock offset and link delay and decides whether the swarm is synchronised.
  4. /swarm/time_sync/status carries the verdict and the offsets:
       - v4_executive_node refuses to start the mission (and to arm) until `synced` is true;
       - estimator_node subtracts `offsets_s[<id>]` from that drone's sensor time stamps.

  Probes are sent quickly until the swarm is synchronised, then slowly to keep the estimate fresh.
"""
import json

from swarm_v4.state_layer.clock_sync import ClockSyncConfig, SwarmClockSync
from swarm_v4.swarm_size import check_drone_count

PROBE_TOPIC = '/swarm/time_sync/probe'
STATUS_TOPIC = '/swarm/time_sync/status'
# A probe that has not been answered after this long is forgotten (seconds).
PROBE_EXPIRY_S = 1.0


def reply_topic(drone_id: str) -> str:
    return f'/swarm/{drone_id}/time_sync/reply'


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    rclpy.init(args=args)

    class ClockSyncNode(Node):
        def __init__(self):
            super().__init__('swarm_clock_sync')
            for name, default in [('drone_ids', ['D1', 'D2', 'D3', 'D4']),
                                  ('sync_probe_hz', 10.0), ('keepalive_probe_hz', 1.0),
                                  ('status_hz', 2.0), ('min_probes', 8),
                                  ('max_round_trip_s', 0.100), ('max_uncertainty_s', 0.030),
                                  # one physics step of the simulated clock (v4_plant_node physics_dt)
                                  ('clock_resolution_s', 0.010)]:
                self.declare_parameter(name, default)
            value = lambda name: self.get_parameter(name).value
            self.ids = sorted(value('drone_ids'))
            check_drone_count(len(self.ids), 'clock_sync_node')
            self.sync = SwarmClockSync(self.ids, ClockSyncConfig(
                min_probes=int(value('min_probes')),
                max_round_trip_s=float(value('max_round_trip_s')),
                max_uncertainty_s=float(value('max_uncertainty_s')),
                clock_resolution_s=float(value('clock_resolution_s'))))
            self.sync_period_s = 1.0 / float(value('sync_probe_hz'))
            self.keepalive_period_s = 1.0 / float(value('keepalive_probe_hz'))
            self.next_seq = 0
            self.sent_at = {}             # seq -> GCS time the probe was sent
            self.last_probe_time = None
            self.was_synced = False

            self.probe_pub = self.create_publisher(String, PROBE_TOPIC, 10)
            self.status_pub = self.create_publisher(String, STATUS_TOPIC, 10)
            for drone in self.ids:
                self.create_subscription(String, reply_topic(drone),
                                         lambda msg, drone=drone: self.on_reply(drone, msg), 20)
            self.create_timer(self.sync_period_s, self.probe_tick)
            self.create_timer(1.0 / float(value('status_hz')), self.publish_status)
            self.get_logger().info(f'clock sync: probing {len(self.ids)} drones before take-off')

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def probe_tick(self):
            """Send the next probe: at the fast rate while unsynchronised, slowly afterwards."""
            now = self.now()
            period = self.keepalive_period_s if self.was_synced else self.sync_period_s
            if self.last_probe_time is not None and now - self.last_probe_time < period - 1e-6:
                return
            self.last_probe_time = now
            self.sent_at = {seq: sent for seq, sent in self.sent_at.items()
                            if now - sent < PROBE_EXPIRY_S}
            self.sent_at[self.next_seq] = now
            message = String()
            message.data = json.dumps({'seq': self.next_seq, 'gcs_send_s': now})
            self.probe_pub.publish(message)
            self.next_seq += 1

        def on_reply(self, drone, message):
            received = self.now()
            try:
                reply = json.loads(message.data)
                sent = self.sent_at.get(int(reply['seq']))
                drone_time = reply.get('drone_time_s')
                drone_time = None if drone_time is None else float(drone_time)
            except (ValueError, TypeError, KeyError):
                return
            if sent is None:
                return                    # reply to an expired or unknown probe
            self.sync.add_probe(drone, sent, received, drone_time)
            if self.sync.all_synced(received) != self.was_synced:
                self.publish_status()     # announce a change immediately

        def publish_status(self):
            now = self.now()
            reason = self.sync.unsynced_reason(now)
            synced = reason is None
            if synced and not self.was_synced:
                offsets = ', '.join(f'{d}={s["offset_ms"]:+.1f}ms(+-{s["uncertainty_ms"]:.1f})'
                                    for d, s in self.sync.summary().items())
                self.get_logger().info(f'clock sync complete: {offsets}')
            elif self.was_synced and not synced:
                self.get_logger().warning(f'clock sync lost: {reason}')
            self.was_synced = synced
            message = String()
            message.data = json.dumps({'stamp': now, 'synced': synced, 'reason': reason,
                                       'offsets_s': self.sync.applied_offsets_s(),
                                       'drones': self.sync.summary()})
            self.status_pub.publish(message)

    node = ClockSyncNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
