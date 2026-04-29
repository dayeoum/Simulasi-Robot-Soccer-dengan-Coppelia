import time
import math
import random # untuk pergerakan random
import json   # untuk menyimpan data log
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

client = RemoteAPIClient()
sim = client.require('sim')

sim.startSimulation()
print("Simulasi Dimulai...")

# MENGAMBIL HANDLE SEMUA OBJECT
# Object Utama Arena
sphere = sim.getObject("/sphere")
goal = sim.getObject("/Target_Gawang_Putih")  

# Handle Kicker
kicker = sim.getObject("/Robot_Lawan_01")
kicker_left = sim.getObject("/leftMotor")
kicker_right = sim.getObject("/rightMotor")

# Handle Keeper
keeper = sim.getObject("/Robot_Pemain")
keeper_left = sim.getObject("/leftMotorK")
keeper_right = sim.getObject("/rightMotorK")

# Handle RandomBot (Partisipator)
random_bot = sim.getObject("/Robot_Lawan_02")
random_left = sim.getObject("/leftMotorr")
random_right = sim.getObject("/rightMotorr")

# PARAMETER KONTROL
# Parameter Kicker
K_P_STEER = 3.5         
K_P_DIST = 4.5          
NORMAL_MAX_SPEED = 7.0  
KICK_MAX_SPEED = 9.0   
KICK_DISTANCE = 0.5     
APPROACH_OFFSET = 0.6   

# Parameter Keeper
K_P_KEEPER = 6.0      
PENALTY_AREA_X = 2.5   
MAX_KEEPER_SPEED = 6.5 
MAX_GOAL_Y_DEVIATION = 1.0 

# Parameter RandomBot
RANDOM_SPEED_LIMIT = 6.5 # Kecepatan maksimal random
FIELD_LIMIT_X = 7.0 
FIELD_LIMIT_Y = 6.0

# INISIALISASI PENYIMPANAN DATA
data_history = []
last_display_time = 0

try:
    start_time = time.time()
    last_random_update = start_time
    
    # Inisialisasi kecepatan awal untuk robot random
    v_rand_left = random.uniform(1.0, RANDOM_SPEED_LIMIT)
    v_rand_right = random.uniform(1.0, RANDOM_SPEED_LIMIT)
    random_state = "Wandering"
    
    # Inisialisasi State awal penendang dan keeper agar tidak Error di print pertama
    kicker_state = "Aligning"
    keeper_state = "Siaga Tengah" # <--- PERBAIKAN DI SINI
    is_kicking = False
    
    # Berjalan selama 60 detik
    while (time.time() - start_time) < 60:
        current_time = time.time()
        elapsed_time = current_time - start_time
        
        # A. Dapatkan posisi semua objek di arena
        sphere_pos = sim.getObjectPosition(sphere, sim.handle_world)
        goal_pos = sim.getObjectPosition(goal, sim.handle_world)
        
        kicker_pos = sim.getObjectPosition(kicker, sim.handle_world)
        kicker_ori = sim.getObjectOrientation(kicker, sim.handle_world) 
        
        keeper_pos = sim.getObjectPosition(keeper, sim.handle_world)
        
        random_bot_pos = sim.getObjectPosition(random_bot, sim.handle_world)

        # PENGAMBILAN & PENAMPILAN DATA REAL-TIME
        # Mengambil kecepatan (velocity). Perlu try-except karena dummy/static object tidak punya velocity
        try: sphere_vel, _ = sim.getObjectVelocity(sphere)
        except: sphere_vel = [0, 0, 0]
        
        try: kicker_vel, _ = sim.getObjectVelocity(kicker)
        except: kicker_vel = [0, 0, 0]
        
        try: keeper_vel, _ = sim.getObjectVelocity(keeper)
        except: keeper_vel = [0, 0, 0]
        
        try: random_vel, _ = sim.getObjectVelocity(random_bot)
        except: random_vel = [0, 0, 0]

        # Simpan struktur data frame saat ini
        current_data_frame = {
            "waktu_simulasi": round(elapsed_time, 3),
            "bola": {"posisi": sphere_pos, "kecepatan": sphere_vel},
            "gawang": {"posisi": goal_pos},
            "kicker": {"posisi": kicker_pos, "kecepatan": kicker_vel},
            "keeper": {"posisi": keeper_pos, "kecepatan": keeper_vel},
            "random_bot": {"posisi": random_bot_pos, "kecepatan": random_vel}
        }
        data_history.append(current_data_frame)

        # Tampilkan secara Real-Time setiap 0.5 detik (agar terminal tidak banjir text)
        if current_time - last_display_time > 0.5:
            print(f"\n[ Time: {elapsed_time:.1f}s ] === DATA REAL-TIME ===")
            print(f"Bola   | Pos: X={sphere_pos[0]:.2f}, Y={sphere_pos[1]:.2f} | Vel: {math.sqrt(sphere_vel[0]**2 + sphere_vel[1]**2):.2f} m/s")
            print(f"Kicker | Pos: X={kicker_pos[0]:.2f}, Y={kicker_pos[1]:.2f} | Vel: {math.sqrt(kicker_vel[0]**2 + kicker_vel[1]**2):.2f} m/s")
            print(f"Keeper | Pos: X={keeper_pos[0]:.2f}, Y={keeper_pos[1]:.2f} | Vel: {math.sqrt(keeper_vel[0]**2 + keeper_vel[1]**2):.2f} m/s")
            print(f"Status | Kicker: {kicker_state:<10} | Keeper: {keeper_state:<12} | RandBot: {random_state:<11}")
            last_display_time = current_time


        # LOGIKA 1: KICKER
        dx_bg = goal_pos[0] - sphere_pos[0]
        dy_bg = goal_pos[1] - sphere_pos[1]
        dist_bg = math.sqrt(dx_bg**2 + dy_bg**2)
        angle_bg = math.atan2(dy_bg, dx_bg)

        # Titik persiapan (approach)
        approach_x = sphere_pos[0] - math.cos(angle_bg) * APPROACH_OFFSET
        approach_y = sphere_pos[1] - math.sin(angle_bg) * APPROACH_OFFSET
        
        # Hitung jarak
        dist_to_approach = math.sqrt((approach_x - kicker_pos[0])**2 + (approach_y - kicker_pos[1])**2)
        dist_to_ball = math.sqrt((sphere_pos[0] - kicker_pos[0])**2 + (sphere_pos[1] - kicker_pos[1])**2)

        # STATE MACHINE (SISTEM KUNCI TARGET)
        if kicker_state != "KICKING!": 
            target_x = approach_x
            target_y = approach_y
            current_max_speed = NORMAL_MAX_SPEED
            is_kicking = False
            kicker_state = "Aligning"
            
            if dist_to_approach < 0.25:
                kicker_state = "KICKING!"
                
        if kicker_state == "KICKING!":
            target_x = goal_pos[0]
            target_y = goal_pos[1]
            current_max_speed = KICK_MAX_SPEED
            is_kicking = True
            
            if dist_to_ball > 0.8 or dist_to_approach > 1.0:
                kicker_state = "Aligning"
                is_kicking = False

        dx = target_x - kicker_pos[0]
        dy = target_y - kicker_pos[1]
        distance_to_target = math.sqrt(dx**2 + dy**2)
        target_angle = math.atan2(dy, dx)
        
        angle_error = target_angle - kicker_ori[2]
        while angle_error > math.pi: angle_error -= 2 * math.pi
        while angle_error < -math.pi: angle_error += 2 * math.pi

        steer = K_P_STEER * angle_error
        
        if is_kicking:
            v_linear = current_max_speed 
        else:
            v_linear = K_P_DIST * distance_to_target
            if abs(angle_error) > 0.5:
                v_linear = 0.5 

        v_kicker_left = v_linear - steer
        v_kicker_right = v_linear + steer
        v_kicker_left = max(min(v_kicker_left, current_max_speed), -current_max_speed)
        v_kicker_right = max(min(v_kicker_right, current_max_speed), -current_max_speed)
        
        sim.setJointTargetVelocity(kicker_left, v_kicker_left)
        sim.setJointTargetVelocity(kicker_right, v_kicker_right)

    
        # LOGIKA 2: KEEPER (PENJAGA GAWANG)
        dist_to_goal_x = abs(sphere_pos[0] - goal_pos[0])

        if dist_to_goal_x < PENALTY_AREA_X:
            target_y_keeper = sphere_pos[1] 
            max_y = goal_pos[1] + MAX_GOAL_Y_DEVIATION
            min_y = goal_pos[1] - MAX_GOAL_Y_DEVIATION
            target_y_keeper = max(min(target_y_keeper, max_y), min_y)
            keeper_state = "Blokir Bola"
        else:
            target_y_keeper = goal_pos[1] 
            keeper_state = "Siaga Tengah"

        error_y_keeper = target_y_keeper - keeper_pos[1]
        v_keeper = K_P_KEEPER * error_y_keeper
        v_keeper = max(min(v_keeper, MAX_KEEPER_SPEED), -MAX_KEEPER_SPEED)

        sim.setJointTargetVelocity(keeper_left, v_keeper)
        sim.setJointTargetVelocity(keeper_right, v_keeper)


        # LOGIKA 3: RANDOM BOT (Robot_Lawan_02)
        if (abs(random_bot_pos[0]) > FIELD_LIMIT_X) or (abs(random_bot_pos[1]) > FIELD_LIMIT_Y):
            v_rand_left = -RANDOM_SPEED_LIMIT
            v_rand_right = RANDOM_SPEED_LIMIT
            random_state = "Turn Around"
            last_random_update = current_time 
            
        else:
            if current_time - last_random_update > 2.0:
                if random.random() < 0.1:
                    v_rand_left = random.uniform(-RANDOM_SPEED_LIMIT, RANDOM_SPEED_LIMIT)
                    v_rand_right = -v_rand_left 
                else:
                    v_rand_left = random.uniform(0, RANDOM_SPEED_LIMIT)
                    v_rand_right = random.uniform(0, RANDOM_SPEED_LIMIT)
                
                random_state = "Wandering"
                last_random_update = current_time
        
        sim.setJointTargetVelocity(random_left, v_rand_left)
        sim.setJointTargetVelocity(random_right, v_rand_right)
        
        time.sleep(0.01)

finally:
    # Matikan keenam motor
    sim.setJointTargetVelocity(kicker_left, 0)
    sim.setJointTargetVelocity(kicker_right, 0)
    sim.setJointTargetVelocity(keeper_left, 0)
    sim.setJointTargetVelocity(keeper_right, 0)
    sim.setJointTargetVelocity(random_left, 0)
    sim.setJointTargetVelocity(random_right, 0)
    sim.stopSimulation()
    print("\nSimulasi Berhenti.")

    # EKSPOR DATA SETELAH BERHENTI
    print("\nMenyimpan log data...")
    with open("log_simulasi_robot.json", "w") as file:
        json.dump(data_history, file, indent=4)
    print(f"BERHASIL! {len(data_history)} frame data telah disimpan ke dalam file 'log_simulasi_robot.json'")