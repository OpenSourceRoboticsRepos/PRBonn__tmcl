#!/usr/bin/env python3
"""Publish an image file as sensor_msgs/Image (bgr8) a few times (no cv_bridge needed)."""
import sys, time
import cv2
import rospy
from sensor_msgs.msg import Image

path, topic = sys.argv[1], sys.argv[2]
img = cv2.resize(cv2.imread(path), (640, 480))
rospy.init_node("pub_image", anonymous=True)
pub = rospy.Publisher(topic, Image, queue_size=1, latch=True)
msg = Image(height=img.shape[0], width=img.shape[1], encoding="bgr8", is_bigendian=0,
            step=img.shape[1] * 3, data=img.tobytes())
for _ in range(int(sys.argv[3]) if len(sys.argv) > 3 else 5):
    msg.header.stamp = rospy.Time.now()
    pub.publish(msg)
    time.sleep(1.5)
