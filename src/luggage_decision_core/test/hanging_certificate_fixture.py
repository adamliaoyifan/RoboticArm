"""An actual ROS service which enters a request and never completes it."""
import signal
import time
from pathlib import Path
import sys
import rclpy
from luggage_msgs.srv import ValidateRouteV2

rclpy.init()
node=rclpy.create_node('mvp_deadline_fixture')
folder=Path(sys.argv[1])
def callback(request,response):
    (folder/'entered').write_text(request.request_id)
    while True:time.sleep(.1)
node.create_service(ValidateRouteV2,'/mvp_deadline_fixture',callback)
try:rclpy.spin(node)
finally:node.destroy_node();rclpy.shutdown()
