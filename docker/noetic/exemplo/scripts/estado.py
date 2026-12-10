#!/usr/bin/env python3
"""Um nó rospy como os do TCC: publica o estado da missão a cada 0,5 s."""
import rospy
from std_msgs.msg import String


def main():
    rospy.init_node("estado")
    ns = rospy.get_param("~namespace", "uav1")
    pub = rospy.Publisher("%s/mission_state" % ns, String, queue_size=10)
    n = 0
    rate = rospy.Rate(2)
    while not rospy.is_shutdown():
        n += 1
        pub.publish(String(data="%s: IDLE %d" % (ns, n)))
        rate.sleep()


if __name__ == "__main__":
    main()
