import tkinter as tk
import random
import heapq

# ==========================
# CONFIGURATION
# ==========================

GRID_SIZE = 15
CELL = 40
INITIAL_BATTERY = 40

# ==========================
# ENVIRONMENT CLASS
# ==========================

class Environment:
    def __init__(self):
        self.grid_size = GRID_SIZE
        self.reset()

    def reset(self):
        self.robot = (0, 0)
        self.queen = (self.grid_size-1, self.grid_size-1)
        self.charge_station = (self.grid_size//2, self.grid_size//2)

        self.obstacles = set()
        self.food = set()

        self.generate_obstacles()
        self.generate_food()

        self.battery = INITIAL_BATTERY
        self.food_eaten = 0
        self.reward = 0

    def generate_obstacles(self):
        for _ in range(40):
            pos = (random.randint(0,GRID_SIZE-1),
                   random.randint(0,GRID_SIZE-1))
            if pos not in [self.robot, self.queen]:
                self.obstacles.add(pos)

    def generate_food(self):
        for _ in range(15):
            pos = (random.randint(0,GRID_SIZE-1),
                   random.randint(0,GRID_SIZE-1))
            if pos not in self.obstacles:
                self.food.add(pos)

# ==========================
# A* PATHFINDING
# ==========================

def heuristic(a, b):
    return abs(a[0]-b[0]) + abs(a[1]-b[1])

def astar(env, start, goal):
    open_list = []
    heapq.heappush(open_list, (0, start))
    came = {}
    g = {start:0}

    while open_list:
        _, current = heapq.heappop(open_list)

        if current == goal:
            path = []
            while current in came:
                path.append(current)
                current = came[current]
            path.append(start)
            return path[::-1]

        for move in [(1,0),(-1,0),(0,1),(0,-1)]:
            nr = current[0]+move[0]
            nc = current[1]+move[1]
            neighbor = (nr,nc)

            if 0<=nr<GRID_SIZE and 0<=nc<GRID_SIZE:
                if neighbor in env.obstacles:
                    continue

                new_cost = g[current]+1
                if neighbor not in g or new_cost<g[neighbor]:
                    g[neighbor]=new_cost
                    priority=new_cost+heuristic(neighbor,goal)
                    heapq.heappush(open_list,(priority,neighbor))
                    came[neighbor]=current
    return None

# ==========================
# AO* HIGH LEVEL DECISION
# ==========================

def ao_star_decision(env):

    # If battery low → AND condition
    if env.battery < 10:

        # OR: choose food or charge
        if env.food:
            nearest_food = min(env.food,
                               key=lambda f: heuristic(env.robot,f))
            return nearest_food
        else:
            return env.charge_station

    # Otherwise go attack queen
    return env.queen

# ==========================
# GUI SIMULATION
# ==========================

class Simulation:
    def __init__(self):
        self.env = Environment()

        self.root = tk.Tk()
        self.root.title("🤖 Advanced AO* Robot Simulation")

        self.canvas = tk.Canvas(self.root,
                                width=GRID_SIZE*CELL,
                                height=GRID_SIZE*CELL)
        self.canvas.pack()

        self.info = tk.Label(self.root, text="")
        self.info.pack()

        self.start_btn = tk.Button(self.root,
                                   text="Start",
                                   command=self.start)
        self.start_btn.pack(side="left")

        self.stop_btn = tk.Button(self.root,
                                  text="Stop",
                                  command=self.stop)
        self.stop_btn.pack(side="left")

        self.running = False

        self.draw()
        self.root.mainloop()

    def draw(self):
        self.canvas.delete("all")

        for r in range(GRID_SIZE):
            for c in range(GRID_SIZE):
                x1=c*CELL; y1=r*CELL
                x2=x1+CELL; y2=y1+CELL
                self.canvas.create_rectangle(x1,y1,x2,y2,outline="gray")

        for obs in self.env.obstacles:
            self.draw_cell(obs,"black")

        for f in self.env.food:
            self.draw_cell(f,"green")

        self.draw_cell(self.env.charge_station,"blue")
        self.draw_cell(self.env.queen,"red")
        self.draw_cell(self.env.robot,"yellow")

        self.info.config(text=f"Battery: {self.env.battery} | "
                              f"Food Eaten: {self.env.food_eaten} | "
                              f"Reward: {self.env.reward}")

    def draw_cell(self,pos,color):
        r,c=pos
        x1=c*CELL+5; y1=r*CELL+5
        x2=x1+CELL-10; y2=y1+CELL-10
        self.canvas.create_rectangle(x1,y1,x2,y2,fill=color)

    def start(self):
        self.running=True
        self.update()

    def stop(self):
        self.running=False

    def update(self):
        if not self.running:
            return

        target = ao_star_decision(self.env)
        path = astar(self.env,self.env.robot,target)

        if path and len(path)>1:
            self.env.robot = path[1]
            self.env.battery -= 1

        # If reached food
        if self.env.robot in self.env.food:
            self.env.food.remove(self.env.robot)
            self.env.battery += 15
            self.env.food_eaten += 1
            self.env.reward += 10

        # If reached charge station
        if self.env.robot == self.env.charge_station:
            self.env.battery = INITIAL_BATTERY

        # If reached queen
        if self.env.robot == self.env.queen:
            self.env.reward += 50
            self.env.queen = (random.randint(0,GRID_SIZE-1),
                              random.randint(0,GRID_SIZE-1))

        # Queen random move
        qr,qc=self.env.queen
        move=random.choice([(1,0),(-1,0),(0,1),(0,-1)])
        newq=(qr+move[0],qc+move[1])
        if 0<=newq[0]<GRID_SIZE and 0<=newq[1]<GRID_SIZE:
            if newq not in self.env.obstacles:
                self.env.queen=newq

        self.draw()
        self.root.after(300,self.update)

# ==========================
# RUN
# ==========================

Simulation()