"""Jazzy array-parameter reproduction and production startup regression."""

import argparse
import sys

import rclpy
from rclpy.exceptions import InvalidParameterTypeException, ParameterUninitializedException
from rclpy.parameter import Parameter


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', choices=['legacy', 'typed', 'missing', 'wheel'])
    args = parser.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = None
    try:
        if args.case == 'wheel':
            from repair_navigation.wheel_odometry import WheelOdometry
            node = WheelOdometry()
            assert list(node.get_parameter('wheel_names').value) == ['fl', 'fr', 'rl', 'rr']
            assert len(node.get_parameter('wheel_rate_matrix').value) == 12
            print('Production WheelOdometry accepted both typed arrays')
            return
        node = rclpy.create_node('array_probe')
        fields = {'wheel_names': Parameter.Type.STRING_ARRAY,
                  'wheel_rate_matrix': Parameter.Type.DOUBLE_ARRAY}
        for name, field_type in fields.items():
            if args.case == 'legacy':
                try:
                    node.declare_parameter(name, [])
                except InvalidParameterTypeException as error:
                    assert 'expecting type \'BYTE_ARRAY\'' in str(error), str(error)
                    print(error)
                else:
                    raise AssertionError(f'{name}: expected BYTE_ARRAY mismatch')
            else:
                node.declare_parameter(name, field_type)
                if args.case == 'missing':
                    try:
                        node.get_parameter(name)
                    except ParameterUninitializedException as error:
                        print(f'{name}: {error.__class__.__name__}')
                    else:
                        raise AssertionError(f'{name}: missing required override was accepted')
                else:
                    actual = node.get_parameter(name)
                    assert actual.type_ == field_type and actual.value
                    print(f'{name}: {actual.type_.name}, length={len(actual.value)}')
        if args.case == 'typed':
            for name in ('pose_covariance_diagonal', 'twist_covariance_diagonal'):
                assert node.declare_parameter(name, [0.1] * 6).type_ == Parameter.Type.DOUBLE_ARRAY
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
