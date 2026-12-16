import math

def main():
    gps_data = read_gps_data("autoX1.csv")
    xy_points = gps_to_xy(gps_data)
    curvatures = calculate_curvatures(xy_points)

def read_gps_data(file_path):
    pass

def gps_to_xy(gps_points):
    # use the first point as the origin (0, 0)
    lat0 = gps_points[0][0]
    lon0 = gps_points[0][1]

    # convert degrees to meters
    lat_scale = 110540
    lon_scale = 111320 * math.cos(math.radians(lat0))

    xy_points = []

    for latitude, longitude in gps_points:
        x = (longitude - lon0) * lon_scale
        y = (latitude - lat0) * lat_scale

        xy_points.append([x, y])

    return xy_points


def calculate_curvatures(xy_points):
    curvatures = [0.0] * len(xy_points)

    for i in range(1, len(xy_points) - 1):
        previous = xy_points[i - 1]
        current = xy_points[i]
        next_point = xy_points[i + 1]

        # a b c = length of sides of triangle
        a = distance(previous, current)
        b = distance(current, next_point)
        c = distance(previous, next_point)

        # Cross product of the two vectors to find area (of parallelogram):
        # previous -> current and current -> next
        # cross product formula: u x v = u.x * v.y - u.y * v.x
        
        # vector1 = current - previous
        vector1_x = current[0] - previous[0]
        vector1_y = current[1] - previous[1]

        # vector2 = next - current
        vector2_x = next_point[0] - current[0]
        vector2_y = next_point[1] - current[1]

        cross = (vector1_x * vector2_y) - (vector1_y * vector2_x)

        # divide by 2 for area of triangle
        area = abs(cross) / 2

        # if a side length of triangle = 0 (distance = 0), invalid triangle -> curvature = 0
        if a == 0 or b == 0 or c == 0:
            curvature = 0.0 # when two of three GPS points are identical / duplicate, ex previous = [10, 5] & current  = [10, 5] so distance = 0
        else:
            # curvature formula C = 4A / abc; A = area, abc = side lengths of triangle
            curvature = (4 * area) / (a * b * c)

        curvatures[i] = curvature

    return curvatures


def distance(point1, point2):
    # distance formula d = √( (x2 - x1)^2 + (y2 - y1)^2 )
    dx = point2[0] - point1[0]
    dy = point2[1] - point1[1]

    return math.sqrt(dx**2 + dy**2)


if __name__ == "__main__":
    main()