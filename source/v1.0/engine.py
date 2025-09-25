import numpy as np

# find the point of intersection between 2 lines (pt1, pt2) and (pt3, pt4)
# line segment intersection algorithm
def line_intersection(pt1, pt2, pt3, pt4):
    denom = (pt1[0] - pt2[0]) * (pt3[1] - pt4[1]) - (pt1[1] - pt2[1]) * (pt3[0] - pt4[0])
    # evil division by zero
    if denom == 0: return None
    t = ((pt1[0] - pt3[0]) * (pt3[1] - pt4[1]) - (pt1[1] - pt3[1]) * (pt3[0] - pt4[0])) / denom
    u = -((pt1[0] - pt2[0]) * (pt1[1] - pt3[1]) - (pt1[1] - pt2[1]) * (pt1[0] - pt3[0])) / denom
    # only if the intersection is between both segments then its valid
    if 0 <= t <= 1 and 0 <= u <= 1:
        x = pt1[0] + t * (pt2[0] - pt1[0])
        y = pt1[1] + t * (pt2[1] - pt1[1])
        return np.array([x, y])
    return None

# detects and resolves collisions between 2 polygons p1 and p2
# e is the coefficient of restitution
# fr is the coefficient of friction
def collision(p1, p2, e=0.3, fr=0.3):
    # if both polygons are completely immovable ignore collision
    if p1.imm == 2 and p2.imm == 2: return
    # if bounding boxes of the 2 polygons overlap they could be colliding
    if (p1.le <= p2.ri and
        p1.ri >= p2.le and
        p1.to <= p2.bo and
        p1.bo >= p2.to):
        # get coordinates of points of both polygons relative to their place on screen
        pts1 = p1.pts + p1.pos
        pts2 = p2.pts + p2.pos
        # define the minimum overlap between the 2 polygons
        minoverlap = float('inf')
        # define the best normal (the normal along which the polygons will be separated)
        bestnormal = None
        # using separating axis theorem to determine if the 2 polygons actually overlap
        for p in [p1, p2]:
            # get all x and all y coordinates of points of the polygon p
            x = p.pts[:,0]
            y = p.pts[:,1]
            for i in range(p.n):
                # get all the edges of the polygon
                ex = x[(i + 1) % p.n] - x[i]
                ey = y[(i + 1) % p.n] - y[i]
                # get the normal of every edge
                normal = np.array([-ey, ex])
                # normalize the normal
                normal /= np.linalg.norm(normal)
                # project both polygons onto the normal
                pp1 = np.dot(pts1, normal)
                pp2 = np.dot(pts2, normal)
                # find the min and max of both dot products
                min1, max1 = np.min(pp1), np.max(pp1)
                min2, max2 = np.min(pp2), np.max(pp2)
                # checks if the polygons overlap
                if max1 < min2 or max2 < min1: return
                # if they do get by how much
                overlap = min(max1, max2) - max(min1, min2)
                # in case the overlap is the smallest for now update minoverlap and bestnormal
                if overlap < minoverlap:
                    minoverlap = overlap
                    bestnormal = normal
        # determine the direction in which the polygons should be separated
        direction = 1 if np.dot(p2.pos - p1.pos, bestnormal) > 0 else -1
        # get the minimum translation vector
        mtv = bestnormal * minoverlap * direction
        # in case one of the polygons is immovable linearly just move the other one fully
        if p1.imm != 0 and p2.imm == 0: p2.pos += mtv
        elif p2.imm != 0 and p1.imm == 0: p1.pos -= mtv
        # separate the polygons
        else:
            p1.pos -= mtv / 2
            p2.pos += mtv / 2
        # define the list of all contact points between the 2 polygons
        cpoints = []
        # find all the contact points
        for i in range(p1.n):
            for j in range(p2.n):
                # for every edge of p1 check if it intersects any edge of p2
                pt1, pt2 = pts1[i], pts1[(i + 1) % p1.n]
                pt3, pt4 = pts2[j], pts2[(j + 1) % p2.n]
                intersection = line_intersection(pt1, pt2, pt3, pt4)
                # if it does intersect add the point to the contact points list
                if intersection is not None: cpoints.append(intersection)
        # if there are no contact points for some reason ig the polygons didnt collide
        if not cpoints: return
        # get the average of all the contact points
        cpoint = np.mean(cpoints, axis=0)
        # get relative positions between the contact point and the center of mass of the polygons
        r1 = cpoint - p1.pos
        r2 = cpoint - p2.pos
        # get velocities of the polygons in relation to the contact point
        v1 = p1.v + np.array([-p1.w * r1[1], p1.w * r1[0]])
        v2 = p2.v + np.array([-p2.w * r2[1], p2.w * r2[0]])
        # get the relative velocity between the polygons in relation to the contact point
        rv = v2 - v1
        # project the relative velocity onto the bestnormal
        rvn = np.dot(rv, bestnormal)
        # get the impulse
        j = -(1 + e) * rvn
        j /= (1 / p1.m + 1 / p2.m +
              np.dot(np.cross(r1, bestnormal), np.cross(r1, bestnormal)) / p1.I +
              np.dot(np.cross(r2, bestnormal), np.cross(r2, bestnormal)) / p2.I)
        # project the impulse onto the best normal
        impulse = j * bestnormal
        # update the linear and angular velocity of the polygons accordingly
        p1.v -= impulse / p1.m
        p2.v += impulse / p2.m
        p1.w -= np.cross(r1, impulse) / p1.I
        p2.w += np.cross(r2, impulse) / p2.I
        # get the tangent, or well the edge of the polygon whose normal bestnormal is
        tangent = np.array([-bestnormal[1], bestnormal[0]])
        # project the relative velocity onto the tangent
        rvt = np.dot(rv, tangent)
        # determine the max possible friction
        maxfr = fr * np.abs(j)
        # get the impulse
        jt = -rvt / (1 / p1.m + 1 / p2.m +
                     np.dot(np.cross(r1, tangent), np.cross(r1, tangent)) / p1.I +
                     np.dot(np.cross(r2, tangent), np.cross(r2, tangent)) / p2.I)
        jt = np.clip(jt, -maxfr, maxfr)
        # project the impulse onto the best normal
        frimpulse = jt * tangent
        # update the linear and angular velocity of the polygons accordingly
        p1.v -= frimpulse / p1.m
        p2.v += frimpulse / p2.m
        p1.w -= np.cross(r1, frimpulse) / p1.I
        p2.w += np.cross(r2, frimpulse) / p2.I

# class that defines a polygon
# pos is the position of the center of mass of the polygon
# pts are all the points (x, y) relative to the pos
# m is the mass of the polygon
# d is the density of the polygon
# imm is the degree of how immovable the polygon is
# imm=0 = moveable, imm=1 = rotates but is linearly stuck, imm=2 = completely immovable
# clr is the colour of the polygon
# tag is a special tag u can give polygons
class Polygon:
    # initialize the polygon
    def __init__(self, pos, pts, m, d, imm=0, clr='', tag=''):
        # turn the position and points into numpy arrays
        self.pos = np.array(pos, float)
        self.pts = np.array(pts, float)
        # set the mass and density
        self.m, self.d = m, d
        # set the amount of points the polygon has
        self.n = len(self.pts)
        # get the temporary area of the polygon
        self.a = self.get_a()
        # adjust the points relative to the center of mass
        self.pts -= self.get_c()
        # scale the points around the center of mass accordingly
        self.pts *= np.sqrt(self.m / self.d / self.a)
        # now calculate the actual area
        self.a = self.m / self.d
        # define velocity and forces vector
        self.v = np.zeros(2)
        self.f = np.zeros(2)
        # define the moment of inertia and angular velocity
        self.I, self.w = self.get_I(), 0
        # set the degree of immovability
        self.imm = imm
        # update the bounding box
        self.update_box()
        # tweak mass and moment of inertia depending on immovability degree
        if self.imm != 0: self.m = float('inf')
        if self.imm == 2: self.I = float('inf')
        # set the colour
        self.clr = clr
        # set the special tag
        self.tag = tag
    # get the area of the polygon using shoelace formula
    def get_a(self):
        # separate x and y coordinates
        x = self.pts[:,0]
        y = self.pts[:,1]
        # funny math or smth
        dot1 = np.dot(x, np.roll(y, -1))
        dot2 = np.dot(y, np.roll(x, -1))
        # return the area of the polygon
        return np.abs(dot1 - dot2) / 2
    # get the centre of mass of the polygon using centroid of a polygon formula
    def get_c(self):
        # separate x and y coordinates
        x = self.pts[:,0]
        y = self.pts[:,1]
        # get the factor for further math stuff
        f = np.abs((x * np.roll(y, -1)) - (y * np.roll(x, -1)))
        # get the coordinates of the center
        cx = np.sum((x + np.roll(x, -1)) * f) / (6 * self.a)
        cy = np.sum((y + np.roll(y, -1)) * f) / (6 * self.a)
        # return the center yay
        return np.array([cx, cy])
    # get the moment of inertia of the polygon using polygonal moment of inertia formula
    def get_I(self):
        # separate the x and y coordinates
        x = self.pts[:,0]
        y = self.pts[:,1]
        # define the numerator
        numerator = 0
        # fun math stuff
        for i in range(self.n):
            xi, yi = x[i], y[i]
            xi1, yi1 = x[(i + 1) % self.n], y[(i + 1) % self.n]
            cross = xi * yi1 - xi1 * yi
            term = (xi**2 + xi * xi1 + xi1**2 + yi**2 + yi * yi1 + yi1**2)
            numerator += cross * term
        # return the moment of inertia
        return np.abs(self.m * numerator / (6 * self.a))
    # rotate the polygon by theta degrees
    def rotate(self, th):
        # get the sine and cosine of th
        sth = np.sin(th)
        cth = np.cos(th)
        # separate the x and y coordinates
        x = self.pts[:,0]
        y = self.pts[:,1]
        # get new rotated x and y
        nx = x * cth - y * sth
        ny = x * sth + y * cth
        # update the points
        self.pts = np.vstack([nx, ny]).T
    # update the bounding box
    def update_box(self):
        # separate the x and y coordinates and get their screen position
        x = self.pts[:,0] + self.pos[0]
        y = self.pts[:,1] + self.pos[1]
        # update the coordinate for all edges
        self.le, self.ri = np.min(x), np.max(x)
        self.to, self.bo = np.min(y), np.max(y)
    # update the polygon by 1 frame using verlet integration
    # dt is delta time and dmp is the damping factor
    def update(self, dt, dmp=0.95):
        # linear update only for moveable polygons
        if self.imm == 0:
            # get acceleration
            acc = self.f / self.m
            # update the position
            self.pos += self.v * dt + 0.5 * acc * dt**2
            # get new acceleration
            nacc = self.f / self.m
            # update the velocity
            self.v += 0.5 * (acc + nacc) * dt
            # damp the velocity
            self.v *= dmp**dt
        # rotational update not for completely immovable polygons
        if self.imm != 2:
            # get angular acceleration
            wacc = 0
            # update the rotation
            self.rotate(self.w * dt + 0.5 * wacc * dt**2)
            # get new angular acceleration
            nwacc = 0
            # update the angular velocity
            self.w += 0.5 * (wacc + nwacc) * dt
            # damp the angular velocity
            self.w *= dmp**dt
        # reset active forces
        self.f = np.zeros(2)
        # update the bounding box
        self.update_box()