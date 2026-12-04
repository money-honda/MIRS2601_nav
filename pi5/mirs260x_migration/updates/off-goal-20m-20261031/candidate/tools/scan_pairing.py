"""Bounded raw/filtered LaserScan pairing. No ROS or motion dependencies."""
from collections import OrderedDict


class RawScanPending(RuntimeError):
    """The exact raw frame has not arrived yet; never substitute another frame."""


class RawScanMismatch(ValueError):
    pass


class RawScanCache:
    def __init__(self,limit=32):
        if type(limit) is not int or not 1<=limit<=128:raise ValueError('Invalid scan cache size')
        self.limit=limit;self.frames=OrderedDict()

    @staticmethod
    def key(scan):
        return scan.header.stamp.sec,scan.header.stamp.nanosec

    def add(self,scan):
        if not 12<=len(scan.ranges)<=20000:return False
        key=self.key(scan)
        self.frames[key]=scan;self.frames.move_to_end(key)
        while len(self.frames)>self.limit:self.frames.popitem(last=False)
        return True

    def ranges_for(self,filtered):
        raw=self.frames.get(self.key(filtered))
        if raw is None:raise RawScanPending('matching_raw_scan_pending')
        fields=('angle_min','angle_max','angle_increment','time_increment','scan_time','range_min','range_max')
        if (raw.header.frame_id!=filtered.header.frame_id or len(raw.ranges)!=len(filtered.ranges)
                or any(getattr(raw,name)!=getattr(filtered,name) for name in fields)):
            raise RawScanMismatch('LiDARの元データと除外後の点群の測定条件が一致しません')
        return raw.ranges
