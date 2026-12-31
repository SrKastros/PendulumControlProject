# Moves the reference of one link smoothly, for every controller.

uint8 link      # 0 for link 1 (shoulder), 1 for link 2 (elbow)
bool spin       # turn without end instead of going to an angle
float64 value   # angle from hanging [rad], or speed [rad/s]
