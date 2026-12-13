std_msgs/Header header

# Name of the state machine's transition table, e.g. "Delivery"
string machine

# One path per region; a machine without parallel regions has one, e.g.
# [["Operating", "Navigating"], ["BatteryOk"]]
StatePath[] active_states

# Last event that a transition handled; empty if none yet
string last_event
