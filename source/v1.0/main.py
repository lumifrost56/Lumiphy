from engine import *
from shapes import *
import pygame as pg
import random, time

# initialize pygame
pg.init()

# define basic things like resolution, screen, clock, colours..
width, height = 1280, 720
screen = pg.display.set_mode((width, height))
clock = pg.time.Clock()
colours = ["red", "green", "blue", "purple", "orange"]

# class that defines the player
# player follows the mouse
class Player(Polygon):
    # initialize the player
    def __init__(self, pos, pts, m, d, imm=0, clr='yellow', tag='player'):
        super().__init__(pos, pts, m, d, imm, clr, tag)
    # update the player by 1 frame
    def update(self, dt):
        # get the mouse position
        mouse = np.array(pg.mouse.get_pos(), float)
        # add a force pulling towards the mouse
        self.f += (mouse - self.pos) * self.m * 20
        # update the players polygon base
        super().update(dt)

# number of dummy polygons
n = 20
# list of dummy polygons
polygons = []
# strength of gravity
g = [0, 2000000]

# create the player and 4 walls
player = Player([640, 360], [[0, 1], [0.951, 0.309], [0.588, -0.809], [-0.588, -0.809], [-0.951, 0.309]], 15000, 1, 0)
rotwall = Polygon([770, 400], [[0, 0], [0, 2], [1, 3], [1, 0]], 10000, 1, 1, "darkgray")
wall1 = Polygon([640, 0], [[0, 0], [0, 50], [5000, 50], [5000, 0]], 50000, 1, 2, "darkgray")
wall2 = Polygon([640, height], [[0, 0], [0, 50], [5000, 50], [5000, 0]], 50000, 1, 2, "darkgray")
wall3 = Polygon([0, 360], [[0, 0], [0, 5000], [50, 5000], [50, 0]], 50000, 1, 2, "darkgray")
wall4 = Polygon([width, 360], [[0, 0], [0, 5000], [50, 5000], [50, 0]], 50000, 1, 2, "darkgray")

# add them to polygons list
polygons.append(player)
polygons.append(rotwall)
polygons.append(wall1)
polygons.append(wall2)
polygons.append(wall3)
polygons.append(wall4)

# generate some random dummy polygons
for i in range(n):
    p = Polygon([300, 300], random.choice([square, pentagon, idk1, idk2, idk3]), random.randint(5000, 7000), 1, 0, random.choice(colours))
    polygons.append(p)

# update all polygons
def update_polygons(dt):
    for p in polygons:
        # add gravity to total force
        p.f += g
        # update
        p.update(dt)

# handle the collisions
def handle_collisions():
    # loop through all combinations to check
    for i in range(len(polygons)):
        for j in range(i + 1, len(polygons)):
            # detect and resolve the collision
            collision(polygons[i], polygons[j])

# draw all the polygons
def draw_polygons():
    for p in polygons:
        # draw the rope for the player
        if p.tag == "player":
            mouse = np.array(pg.mouse.get_pos(), float)
            pg.draw.line(screen, "brown", p.pos, mouse, 10)
            pg.draw.circle(screen, "red", mouse, 5)
        # draw the polygon
        pg.draw.polygon(screen, p.clr, p.pts + p.pos)
        pg.draw.polygon(screen, "gray", p.pts + p.pos, 5)
        # decoration for rotating immovables
        if p.imm == 1: pg.draw.circle(screen, "gray", p.pos, 5)

# time before frame end
lt = time.time()
# exit trigger
xt = False

# main game loop
while True:
    # calculate delta time
    dt = time.time() - lt
    # update time before frame end
    lt = time.time()
    # check for events
    for event in pg.event.get():
        if event.type == pg.QUIT: xt = True
    # exit if triggered
    if xt: break
    # update polygons
    update_polygons(dt)
    # handle the collision of polygons
    handle_collisions()
    # refresh the screen
    screen.fill((50, 0, 50))
    # draw updated polygons
    draw_polygons()
    # update the screen
    pg.display.flip()
    #clock.tick(144)

# exit at the end

pg.quit()
