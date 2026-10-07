# SIMULATION PRIVATE: all producers/consumers run on the same host and share
# time.monotonic(). Never send this clock value over CAN or another host.
# Expiry protects against delayed commands as well as a stopped publisher.
string session_id
uint64 sequence
float64 valid_until
float64 linear
float64 angular
