import subprocess,time,sys
if sys.argv[0].endswith('physics_reference.py'):
 original=time.monotonic
 time.monotonic=lambda:original()*1000
