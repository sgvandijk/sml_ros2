std_msgs/Header header

# Name of the state machine's transition table, e.g. "Delivery"
string machine

# Outermost first, e.g. ["Operating", "Navigating"]
string[] active_states

# Last event that a transition handled; empty if none yet
string last_event
