# How an active state was entered

# With the composite states it is in, e.g. "Operating/Navigating"
string state

# The state the machine left for it. Empty for a state entered at the start, or
# as the initial state of a composite state.
string source

# The event that led to it; empty at the start
string event

builtin_interfaces/Time since
