from controller import Supervisor
import math
import sys

GRID_SIZE = 14
TILE_SIZE = 0.25 
ORIGIN_X = -8.0   
ORIGIN_Y = -8.0   
OFFSET = TILE_SIZE / 2  

# 1: Vật cản cố định, 2: Chờ thu hoạch (Bỏ qua), 3: Có thể thu hoạch 4-9: các trọng số
grid = [
    [0, 0, 0, 1, 1, 1, 6, 3, 3, 3, 1, 1, 9, 5], 
    [7, 3, 9, 8, 1, 1, 1, 5, 6, 4, 1, 1, 8, 9], 
    [0, 0, 9, 9, 7, 8, 5, 6, 9, 4, 7, 8, 5, 6], 
    [9, 4, 1, 3, 3, 8, 3, 3, 3, 2, 5, 6, 9, 4], 
    [3, 7, 8, 3, 3, 5, 3, 3, 3, 2, 9, 4, 7, 8], 
    [3, 5, 6, 9, 4, 7, 8, 5, 6, 9, 4, 3, 3, 7], 
    [8, 5, 6, 9, 4, 7, 8, 5, 6, 9, 4, 3, 3, 8], 
    [5, 6, 9, 4, 3, 3, 7, 8, 1, 1, 5, 3, 3, 9], 
    [4, 3, 7, 8, 3, 3, 5, 6, 1, 1, 9, 4, 7, 8], 
    [5, 3, 6, 9, 3, 3, 4, 7, 1, 1, 8, 2, 5, 2], 
    [6, 3, 9, 4, 7, 8, 5, 6, 9, 4, 7, 2, 8, 2], 
    [9, 3, 1, 1, 5, 6, 3, 3, 4, 7, 8, 2, 5, 2], 
    [4, 7, 8, 5, 6, 9, 3, 3, 4, 3, 7, 8, 5, 6], 
    [9, 4, 7, 8, 5, 6, 9, 4, 7, 3, 3, 2, 2, 3]  
]

#2. Quy đổi tọa độ 
def world_to_grid(x, y):
    col = int((x - ORIGIN_X) / TILE_SIZE)
    # Đảo ngược trục Y để start luôn ở (0,0)
    row = (GRID_SIZE - 1) - int((y - ORIGIN_Y) / TILE_SIZE)
    return row, col

def grid_to_world(row, col):
    x = ORIGIN_X + col * TILE_SIZE + OFFSET
    y = ORIGIN_Y + ((GRID_SIZE - 1) - row) * TILE_SIZE + OFFSET
    return x, y

# A*
def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def a_star(start, goal):
    if start == goal: return [start], 0
    neighbors = [(0, 1), (1, 0), (0, -1), (-1, 0)]
    close_set = set()
    came_from = {}
    gscore = {start: 0}
    fscore = {start: heuristic(start, goal)}
    oheap = [start]

    while oheap:
        current = min(oheap, key=lambda x: fscore.get(x, float('inf')))
        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            return path[::-1], gscore[goal]

        oheap.remove(current)
        close_set.add(current)
        for dr, dc in neighbors:
            nr, nc = current[0] + dr, current[1] + dc
           
            if 0 <= nr < GRID_SIZE and 0 <= nc < GRID_SIZE:
                if grid[nr][nc] in [1, 2, 3]: 
                    continue
            else: 
                continue
            
            neighbor = (nr, nc)
            if neighbor in close_set: continue
            
            # Tính điểm bằng cách cộng trọng số của ô sắp bước vào
            step_weight = grid[nr][nc]
            tent_g = gscore[current] + step_weight
            
            if neighbor not in oheap or tent_g < gscore.get(neighbor, float('inf')):
                came_from[neighbor] = current
                gscore[neighbor] = tent_g
                fscore[neighbor] = tent_g + heuristic(neighbor, goal)
                if neighbor not in oheap: oheap.append(neighbor)
                
    return None, float('inf')

# setup e-puck
supervisor = Supervisor()
timestep = int(supervisor.getBasicTimeStep())
robot_node = supervisor.getSelf()
trans_field = robot_node.getField("translation")
rot_field = robot_node.getField("rotation")

left_motor = supervisor.getDevice('left wheel motor')
right_motor = supervisor.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))

left_motor.setVelocity(0)
right_motor.setVelocity(0)

# Lấy vị trí xuất phát
init_trans = trans_field.getSFVec3f()
start_row, start_col = world_to_grid(init_trans[0], init_trans[1])
start_node = (start_row, start_col)

print(f"Vị trí xuất phát của robot: {start_node}")

# Goal
r_g = 13   
c_g = 13

print(f"Thu hoạch tại vị trí:({r_g}, {c_g})")

if 0 <= r_g < GRID_SIZE and 0 <= c_g < GRID_SIZE:
    cell_type = grid[r_g][c_g]
    if cell_type not in [1, 2, 3]:
        print("Không có gì để thu hoạch")
        sys.exit()
    elif cell_type == 1:
        print("Đây là vật cản")
        sys.exit()
    elif cell_type == 2:
        print("Cây chưa thể thu hoạch")
        sys.exit()
    elif cell_type == 3:
        print("Có thể thu hoạch. Đang tính toán lộ trình...")
else:
    print("Tọa độ nằm ngoài bản đồ.")
    sys.exit()

goal_node = (r_g, c_g)

# Tính toán và so sánh trọng số
def get_valid_stand_nodes(goal):
    opts = []
    for dr, dc in [(0,1), (0,-1), (1,0), (-1,0)]:
        nr, nc = goal[0]+dr, goal[1]+dc
        if 0 <= nr < GRID_SIZE and 0 <= nc < GRID_SIZE and grid[nr][nc] not in [1, 2, 3]:
            opts.append((nr, nc))
    return opts

valid_stand_nodes = get_valid_stand_nodes(goal_node)
if not valid_stand_nodes:
    print("Không tìm thấy ô đường đi nào trống cạnh mục tiêu để đứng!")
    sys.exit()

best_path_to = None
best_stand_node = None
min_total_weight = float('inf') 

for sn in valid_stand_nodes:
    p_to, path_weight = a_star(start_node, sn)
    if p_to:
        if path_weight < min_total_weight:
            min_total_weight = path_weight
            best_path_to = p_to
            best_stand_node = sn

if best_path_to is None:
    print("Mục tiêu bị chặn hoàn toàn, không thể đi")
    sys.exit()

stand_node = best_stand_node
path_to = best_path_to

path_back = path_to[::-1]

# lộ trình cả đi và về
full_path = path_to + path_back[1:]
print(f"Đi tới điểm: {stand_node} với trọng số tối ưu là {min_total_weight}")
print(f"Lộ trình di chuyển: {full_path}")

# Vòng lặp
idx = 1
state = "TURN"
harvest_done = False
stop_start_time = 0

while supervisor.step(timestep) != -1:
    if idx >= len(full_path):
        left_motor.setVelocity(0)
        right_motor.setVelocity(0)
        print("Đã về đích an toàn. Hoàn tất nhiệm vụ!")
        break

    pos = trans_field.getSFVec3f()
    rot = rot_field.getSFRotation()
    angle = rot[3] if rot[2] > 0 else -rot[3]

    target_node = full_path[idx]
    target_x, target_y = grid_to_world(target_node[0], target_node[1])
    
    dist = math.sqrt((target_x - pos[0])**2 + (target_y - pos[1])**2)
    target_angle = math.atan2(target_y - pos[1], target_x - pos[0])
    
    err_angle = target_angle - angle
    while err_angle > math.pi: err_angle -= 2*math.pi
    while err_angle < -math.pi: err_angle += 2*math.pi

    # Logic tại điểm thu hoạch
    if full_path[idx-1] == stand_node and not harvest_done:
        left_motor.setVelocity(0)
        right_motor.setVelocity(0)
        if stop_start_time == 0: 
            stop_start_time = supervisor.getTime()
            print("Đang tiến hành thu hoạch...")
        if supervisor.getTime() - stop_start_time > 2.0:
            harvest_done = True
            print("Thu hoạch xong! Tiến hành di chuyển về vị trí ban đầu...")
        continue

    # State di chuyển
    if state == "TURN":
        if abs(err_angle) > 0.05:
            left_motor.setVelocity(-1.0 if err_angle > 0 else 1.0)
            right_motor.setVelocity(1.0 if err_angle > 0 else -1.0)
        else:
            state = "MOVE"
    
    elif state == "MOVE":
        if dist < 0.05: 
            idx += 1
            state = "TURN"
        else:
            base_speed = 3.0
            kp = 2.0
            left_motor.setVelocity(base_speed - err_angle * kp)
            right_motor.setVelocity(base_speed + err_angle * kp)