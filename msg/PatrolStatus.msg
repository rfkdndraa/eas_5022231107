# Status misi patroli (dipublish oleh mission_manager)
Header header
string state             # IDLE, RUNNING, RETURNING_HOME, DONE, STOPPED
uint8 current_index      # indeks titik yang sedang dituju (0-based)
uint8 total              # jumlah titik patroli (tanpa titik home)
string current_name
float32 distance_to_goal # [m] jarak lurus robot ke goal, dari feedback move_base
uint8 reached
uint8 failed
