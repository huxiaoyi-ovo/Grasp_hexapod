from grasp_hexapod_simulation.launches import simulation


def generate_launch_description():
    return simulation("isaac_replay")
