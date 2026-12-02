#!/usr/bin/env python3
import glob
import os
import sqlite3
import time
import math
import numpy as np
import matplotlib.pyplot as plt
import PyKDL
import xacro
import rosbag2_py
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from cw2q4.iiwa14DynKDL import Iiwa14DynamicKDL
from cw2q4.iiwa14DynStudent import Iiwa14DynamicStudent
from cw2q4.urdf_kdl_utils import build_kdl_chain_from_urdf

############################################################################
# BEGIN STUDENT CODE: open_coding






# END STUDENT CODE: open_coding
############################################################################
