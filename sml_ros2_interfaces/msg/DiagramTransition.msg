string TERMINATED="[*]"

# Paths of states
string source
# Empty for an internal transition, TERMINATED for one that ends the machine or
# composite state
string target

# "entry" and "exit" for those actions; empty for an anonymous transition
string event

# As written in the table, e.g. "RetriesLeft && !IsFirstFailure" and
# "(UseRetry, Navigate)". Empty if there is none.
string guard
string action
