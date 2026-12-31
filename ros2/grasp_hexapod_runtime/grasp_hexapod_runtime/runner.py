"""Finish active callbacks before shutting down a CLI node's ROS context."""
from contextlib import contextmanager, ExitStack
import signal

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.signals import SignalHandlerOptions


@contextmanager
def node_session(factory, before_destroy=None):
    """Yield the node and a bounded spin loop on the CLI's main thread."""
    stopped = False

    def stop(_signum, _frame):
        nonlocal stopped
        stopped = True

    def spin():
        # Register once for the entire loop. The global spin_once helper
        # otherwise wakes the executor on every add/remove cycle.
        with ExitStack() as loop:
            try:
                executor = SingleThreadedExecutor(context=node.context)
                loop.callback(executor.shutdown)
                loop.callback(executor.remove_node, node)
                executor.add_node(node)
                while not stopped and rclpy.ok():
                    executor.spin_once(timeout_sec=.05)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            except _rclpy.RCLError as error:
                # Humble may lose the context while building the executor wait set.
                if node.context.ok() or 'the given context is not valid' not in str(error):
                    raise

    with ExitStack() as cleanup:
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous = signal.signal(sig, stop)
            cleanup.callback(signal.signal, sig, previous)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        cleanup.callback(rclpy.try_shutdown)
        node = factory()
        cleanup.callback(node.destroy_node)
        if before_destroy is not None:
            cleanup.callback(before_destroy, node)
        yield node, spin


def run_node(factory, before_destroy=None):
    with node_session(factory, before_destroy) as (_, spin):
        spin()
