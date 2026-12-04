# State of the guide handle the user holds.
std_msgs/Header header

bool faster        # button: walk faster (one pace level up)
bool slower        # button: walk slower (one pace level down)
bool stop          # button: pause / resume
bool read_signs    # button: look around and read nearby signs aloud

# Pull force on the handle in newtons (load cell).
# -1.0 means "no force sensor fitted" -> grip is not checked.
float32 grip_force
