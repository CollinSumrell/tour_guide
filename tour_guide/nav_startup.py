#!/usr/bin/env python3

import time

from lifecycle_msgs.msg import State
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from lifecycle_msgs.srv import GetState
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


# brings up localization, waits for a 2D pose estimate, then brings up
# nav2 and keeps publishing whether everything is still alive
class NavStartup(Node):
    def __init__(self):
        super().__init__('nav_startup')

        self.localization = ('map_server', 'amcl')
        self.navigation = (
            'controller_server', 'smoother_server', 'planner_server',
            'behavior_server', 'velocity_smoother', 'collision_monitor',
            'bt_navigator',
        )
        self.nodes = self.localization + self.navigation

        self.service_timeout = 3.0
        self.change_state_wait = 10.0
        self.stable_state_timeout = 75.0
        self.transition_timeout = 70.0
        self.max_tf_age = 1.5
        self.health_period = 1.0

        self.announced_ready = False
        self.state_clients = {
            name: self.create_client(GetState, f'/{name}/get_state')
            for name in self.nodes
        }
        self.transition_clients = {
            name: self.create_client(ChangeState, f'/{name}/change_state')
            for name in self.nodes
        }
        self.ready_pub = self.create_publisher(
            Bool, '/tour_guide/navigation_ready', 1
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def get_state(self, name):
        client = self.state_clients[name]
        if not client.wait_for_service(timeout_sec=self.service_timeout):
            return None
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=self.service_timeout
        )
        if not future.done():
            future.cancel()
            return None
        return future.result().current_state

    # the service might not be discovered yet, or the node might be in
    # the middle of a transition (query until ready)
    def wait_for_state(self, name):
        deadline = time.monotonic() + self.stable_state_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            state = self.get_state(name)
            # ids 1-4 are the primary states (unconfigured..finalized)
            if state is not None and 1 <= state.id <= 4:
                return state
            time.sleep(0.5)
        raise RuntimeError(
            f'/{name}: could not obtain a stable lifecycle state'
        )

    def transition(self, name, source, target, transition_id, label):
        client = self.transition_clients[name]
        # do multiple attempts
        for attempt in range(2):
            state = self.wait_for_state(name)
            if state.id == target or (
                target == State.PRIMARY_STATE_INACTIVE
                and state.id == State.PRIMARY_STATE_ACTIVE
            ):
                return
            if state.id != source:
                raise RuntimeError(
                    f'/{name}: cannot {label} from {state.label}'
                )
            if not client.wait_for_service(
                timeout_sec=self.change_state_wait
            ):
                raise RuntimeError(
                    f'/{name}: change_state service unavailable'
                )

            self.get_logger().info(
                f'{label.capitalize()} /{name} (attempt {attempt + 1})'
            )
            request = ChangeState.Request()
            request.transition.id = transition_id
            future = client.call_async(request)
            rclpy.spin_until_future_complete(
                self, future, timeout_sec=self.transition_timeout
            )
            timed_out = not future.done()
            if timed_out:
                future.cancel()

            state = self.wait_for_state(name)
            if state.id == target:
                self.get_logger().info(f'/{name} is {state.label}')
                return
            if timed_out:
                # the request might still be running, so dont send it again
                raise RuntimeError(
                    f'/{name}: {label} timed out; state is {state.label}'
                )
            self.get_logger().warning(
                f'/{name}: {label} did not reach the requested state'
            )

        raise RuntimeError(f'/{name}: {label} failed twice')

    # configure everything in the group, then activate everything
    def start_group(self, names):
        for name in names:
            self.transition(
                name,
                State.PRIMARY_STATE_UNCONFIGURED,
                State.PRIMARY_STATE_INACTIVE,
                Transition.TRANSITION_CONFIGURE,
                'configure',
            )
        for name in names:
            self.transition(
                name,
                State.PRIMARY_STATE_INACTIVE,
                State.PRIMARY_STATE_ACTIVE,
                Transition.TRANSITION_ACTIVATE,
                'activate',
            )

    # map to base_link only shows up once amcl has a pose estimate
    def wait_for_localization(self):
        self.get_logger().info(
            'Set the robot position with 2D Pose Estimate in RViz'
        )
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            try:
                transform = self.tf_buffer.lookup_transform(
                    'map', 'base_link', Time()
                )
            except TransformException:
                continue
            stamp = Time.from_msg(transform.header.stamp).nanoseconds / 1e9
            now = self.get_clock().now().nanoseconds / 1e9
            if abs(now - stamp) <= self.max_tf_age:
                return

    # Ask every node for its state at once, returns a problem or None
    def check_health(self):
        futures = {}
        for name, client in self.state_clients.items():
            if not client.service_is_ready():
                return f'/{name}: get_state service disappeared'
            futures[name] = client.call_async(GetState.Request())

        deadline = time.monotonic() + self.service_timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if all(future.done() for future in futures.values()):
                break
            rclpy.spin_once(self, timeout_sec=0.1)

        for name, future in futures.items():
            if not future.done():
                for pending in futures.values():
                    if not pending.done():
                        pending.cancel()
                return f'/{name}: lifecycle health check timed out'
            if future.result().current_state.id != State.PRIMARY_STATE_ACTIVE:
                return f'/{name}: no longer active'
        return None

    def run(self):
        self.ready_pub.publish(Bool(data=False))
        self.start_group(self.localization)
        self.wait_for_localization()
        self.start_group(self.navigation)
        self.get_logger().info('Startup finished; checking Nav2 health')

        # route_replay listens to this and stops if it goes false or quiet
        while rclpy.ok():
            failure = self.check_health()
            if failure:
                raise RuntimeError(failure)
            if not self.announced_ready:
                self.get_logger().info('Nav2 ready: you can run route_replay')
                self.announced_ready = True
            self.ready_pub.publish(Bool(data=True))
            time.sleep(self.health_period)


def main():
    rclpy.init()
    node = NavStartup()

    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as error:
        node.get_logger().error(f'Nav2 startup/health failure: {error}')
        node.get_logger().error(
            'Stop replay and check the launch log before restarting'
        )
    finally:
        if rclpy.ok():
            node.ready_pub.publish(Bool(data=False))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
