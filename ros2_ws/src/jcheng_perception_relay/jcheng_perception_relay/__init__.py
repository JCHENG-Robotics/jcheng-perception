"""Cross-domain uplink relay for the perception capability.

The node joins the perception domain (source) and the capability domain 42
(sink) with two independent rclpy contexts. It copies the compressed frames
unchanged: no decode, no re-encode, no stamp rewrite. The learning inference
node consumes the same topic names on 42.
"""

__version__ = '0.1.0'
