"""Bounded raw scan wait for joint source-time coverage, no stale replay."""
from collections import deque
import math

class TimedScanQueue:
    def __init__(self,margin=.02,max_age=.25):
        self.margin=margin;self.max_age=max_age;self.frames=deque();self.dropped=0
    def push(self,frame,end,imu_stamp):
        if not math.isfinite(end):raise ValueError('扫描结束时间无效')
        self.frames.append((frame,end,imu_stamp))
        while len(self.frames)>4:self.frames.popleft();self.dropped+=1
    def pop_ready(self,latest_source,now):
        while self.frames and now-self.frames[0][1]>self.max_age:
            self.frames.popleft();self.dropped+=1
        if not self.frames or latest_source is None:return None
        if latest_source<self.frames[0][1]+self.margin:return None
        frame,_,imu=self.frames.popleft();return frame,imu
