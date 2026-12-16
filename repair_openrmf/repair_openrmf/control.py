from repair_control.control_node import main as run_control

from .rmf_backend import RmfBackend


def main():
    run_control(RmfBackend)
