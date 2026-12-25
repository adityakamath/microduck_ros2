# A block of decoded microphone samples. The stamp is the block's receipt time.
std_msgs/Header header
uint32 sample_rate
uint16 channels
# Interleaved signed 16-bit PCM, little-endian.
uint8[] data
