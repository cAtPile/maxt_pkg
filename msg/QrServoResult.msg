# Original decoded QR content.
string qr_id
# GPS sample captured for this servo result. Preserve its original header.
sensor_msgs/NavSatFix fix
# Aircraft local position at QR alignment, in the original pose frame.
geometry_msgs/PointStamped local_position
