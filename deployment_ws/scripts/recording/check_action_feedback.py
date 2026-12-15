"""Write synthetic action feedback offline and decode using only the MCAP schemas."""
from importlib import import_module
from pathlib import Path
import sys

from mcap.reader import make_reader
from rclpy.serialization import serialize_message
import rosbag2_py as bag
from rosbags.typesys import get_types_from_msg, get_typestore, Stores
from rosbags.typesys.msg import normalize_msgtype


SAMPLES = {
    'luggage_msgs/ExecutePickupViewV2': ('stage', 'pickup'),
    'luggage_msgs/RecoverOrSkipBoxV1': ('stage', 'recover'),
    'luggage_msgs/ExecuteJointOperationV2': ('stage', 'sample'),
    'realsense2_camera_msgs/TriggeredCalibration': ('progress', 0.75),
    'moveit_msgs/MoveGroup': ('state', 'planning'),
    'moveit_msgs/ExecuteTrajectory': ('state', 'test'),
    'control_msgs/FollowJointTrajectory': ('joint_names', ['j1', 'j2']),
}


def write_samples(path):
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(path), storage_id='mcap'),
                bag.ConverterOptions('cdr', 'cdr'))
    for index, (entry, (field, value)) in enumerate(SAMPLES.items(), 1):
        package, action = entry.split('/')
        cls = getattr(import_module(package + '.action'), action)
        msg = cls.Impl.FeedbackMessage()
        msg.goal_id.uuid[0] = index
        setattr(msg.feedback, field, value)
        if field == 'joint_names':
            for point in (msg.feedback.desired, msg.feedback.actual, msg.feedback.error):
                for key in ('positions', 'velocities', 'accelerations', 'effort'):
                    setattr(point, key, [1.0, 2.0])
        name = f'/test/{action}/_action/feedback'
        writer.create_topic(bag.TopicMetadata(
            name=name, type=f'{package}/action/{action}_FeedbackMessage', serialization_format='cdr'))
        writer.write(name, serialize_message(msg), index)


def verify(path):
    with next(path.glob('*.mcap')).open('rb') as stream:
        reader = make_reader(stream, validate_crcs=True)
        for index, (entry, record) in enumerate(
                zip(SAMPLES, reader.iter_messages(), strict=True), 1):
            schema, channel, msg = record
            field, expected = SAMPLES[entry]
            package, action = entry.split('/')
            assert schema.name == f'{package}/action/{action}_FeedbackMessage'
            assert schema.encoding == 'ros2msg' and schema.data
            store = get_typestore(Stores.EMPTY)
            store.register(get_types_from_msg(schema.data.decode(), schema.name))
            data = store.deserialize_cdr(msg.data, normalize_msgtype(schema.name))
            assert data.goal_id.uuid[0] == index
            assert getattr(data.feedback, field) == expected
            print('decoded', channel.topic)


if __name__ == '__main__':
    output = Path(sys.argv[1])
    write_samples(output)
    verify(output)
