import rospy
import math
from perception_msgs.msg import PerceptionObjects, PerceptionLocalization
from common_msgs.msg import cloudpants, cloudpant

global ego
global last_ego
global vTarget

def UpdateEgo(data):
    global ego
    global last_ego
    last_ego = ego
    ego = [data.frame_unmber, data.longitude, data.latitude,
                math.sqrt(data.velocity_x ** 2 + data.velocity_y ** 2),
                math.sqrt(data.accel_x ** 2 + data.accel_y ** 2), 
                data.yaw, 2, 5, data.position_x, data.position_y]
    # print(ego)

def UpdateVirtualTarget(data):
    print(data)
    print(data.pants[0].longitude)



def main():
    
    global ego
    global last_ego
    global vTarget
    ego = []
    vTarget = []

    rospy.init_node("virtualTarject", anonymous=True)
    rospy.Subscriber("cicv_location", PerceptionLocalization, UpdateEgo)
    # rospy.Subscriber("/cloud/cloudobjects", cloudpants, UpdateVirtualTarget)

    rospy.Rate(10)

    vTargetPub = rospy.Publisher("/cloud/cloudobjects", cloudpants, queue_size=10)
    #duwenjian
    #index
    while True:
        vtCloudpants = cloudpants()
        vtCloudpants.timestamp = 1
        vtCloudpants.frameId = 1
        vtCloudpants.count = 1
        vtCloudpants.pants = []

        vtCloudpant = cloudpant()
        vtCloudpant.Id = '5215'
        vtCloudpant.vehicletype = 666
        vtCloudpant.length = 4.8
        vtCloudpant.width = 1.8
        vtCloudpant.height = 5.2
        vtCloudpant.longitude = 108.8955417
        vtCloudpant.latitude = 34.374295
        vtCloudpant.locationConfidence = 1
        vtCloudpant.speed = 0
        vtCloudpant.courseAngle = 4.8
        vtCloudpant.sportConfidence = 1

        vtCloudpants.pants.append(vtCloudpant)

        vTargetPub.publish(vtCloudpants)
        rospy.sleep(0.1)
 
    rospy.spin()

if __name__ == '__main__':
    main()