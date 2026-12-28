
uint8 MODE_VELOCITY = 0
uint8 MODE_POSITION = 1

uint8 ACTION_IDLE = 0
uint8 ACTION_DOWN_FINISH = 1
uint8 ACTION_UP_FINISH = 2
uint8 ACTION_IS_DOWN = 3
uint8 ACTION_IS_UP = 4

uint8 mode
int8 target_velocity  # unit: %  [+: up  -: down]
int8 real_velocity  # unit: %  [+: up  -: down]
uint8 action
int16 target_hight  # unit: mm
int16 real_hight  # unit: mm
