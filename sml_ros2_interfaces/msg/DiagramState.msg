# With the composite states it is in, e.g. "Operating/Navigating"
string path

# Counts the parallel regions of the table the state is in
uint32 region

bool initial

# Entering the composite state resumes the state that was last active
bool history
