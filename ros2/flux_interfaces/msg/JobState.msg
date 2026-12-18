# What the cell is doing now: the operator screen and the web demo show this.
uint8 IDLE=0
uint8 FIND_PART=1
uint8 SCAN=2
uint8 MOVE=3
uint8 WELD=4
uint8 OPERATOR=5
uint8 DONE=6
uint8 FAULT=7
std_msgs/Header header
uint8 step
string seam
uint32 seams_done
uint32 seams_total
string text                       # plain words, e.g. "Scanning a seam with the laser"
