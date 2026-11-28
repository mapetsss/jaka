"""Own ROS startup resources without depending on the simulation runtime."""

from contextlib import ExitStack


def run_ros_node(*, ros, node_factory, executor_factory, args=None):
    """Release every acquired resource on startup failure or normal exit.

    Factories defer construction until cleanup is registered. Executor shutdown
    precedes node destruction, which precedes context shutdown. ExitStack still
    attempts later cleanup if an earlier cleanup raises; errors remain visible.
    """
    ros.init(args=args)

    def shutdown_context():
        if ros.ok():
            ros.shutdown()

    with ExitStack() as cleanup:
        cleanup.callback(shutdown_context)
        node = node_factory()
        cleanup.callback(node.destroy_node)
        executor = executor_factory()
        cleanup.callback(executor.shutdown)
        executor.add_node(node)
        try:
            executor.spin()
        except KeyboardInterrupt:
            pass
