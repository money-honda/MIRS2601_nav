"""Distance bounds for the 5 m standalone test, leaving legacy settings unchanged."""
from dataclasses import asdict
import math
from local_approach_settings import ApproachSettings

class ShapeApproachSettings(ApproachSettings):
    def __post_init__(self):
        # Reuse all original speed, timeout, pulse and alignment validation.
        values=asdict(self);values.update(stop_distance_m=1.,reference_distance_m=1.5)
        ApproachSettings(**values)
        if any(type(v) not in (int,float) or not math.isfinite(v)
               for v in (self.stop_distance_m,self.reference_distance_m)):
            raise ValueError('Invalid body-relative standoff')
        if not .65<=self.stop_distance_m<self.reference_distance_m<=5.5:
            raise ValueError('Body-relative standoff exceeds the test tracking range')
