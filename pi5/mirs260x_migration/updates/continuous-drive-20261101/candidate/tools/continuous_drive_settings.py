"""Continuous travel; stop and realign at arrival, obstacle or cancellation."""
import hashlib,json

CONTINUOUS_LINEAR_DRIVE = True

if type(CONTINUOUS_LINEAR_DRIVE) is not bool:raise ValueError('CONTINUOUS_LINEAR_DRIVE must be bool')
SETTINGS_ID=hashlib.sha256(json.dumps({'continuous_linear_drive':CONTINUOUS_LINEAR_DRIVE},sort_keys=True).encode()).hexdigest()
