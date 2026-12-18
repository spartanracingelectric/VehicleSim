import math
import csv
import pandas as pd

def main():
    gps_data = read_gps_data("tests/laptime_sim/autoX1.csv")
    xy_points = gps_to_xy(gps_data)
    curvatures = calculate_curvatures(xy_points)
    distances = calculate_segment_distances(xy_points) # distances between each point (list length: points-1)
    speed_limits = calculate_cornering_speed_limits(curvatures) # max speeds at each point individually
    speeds = simulate_speed(distances, speed_limits) # can add max acceleration and braking in parameters, limits speed based on acceleration and braking
    lap_time = calculate_lap_time(speeds, distances) 

    print(f"Lap time: {lap_time:.2f} seconds")
    print(f"Lap time: {lap_time / 60:.2f} minutes")
    print(f"Number of GPS rows: {len(gps_data)}") # verify the number of rows ("Number of GPS rows: 19401")
    print("Verify the first 5 GPS coordinate rows:") 
    for row_number, coordinate in enumerate(gps_data[:5], start=1):
        print(f"Row {row_number}: {coordinate}")




def read_gps_data(file_path):
    """
    Returns a list of paired coordinates [(latitude, longitude), (latitude, longitude), ...]
    """
    
    # find the header row
    # the csv_file is the object created 
    with open(file_path, mode="r", newline="") as csv_file:

        # the csv reader object
        reader = csv.reader(csv_file)
    
        # count the row number starting from 0
        for row_number, row in enumerate(reader):

            # normalize data by removing whitespace from each column name.  
            columns = {value.strip() for value in row}
            
            # every item in set must be in that row
            if {"Time", "GPS Latitude", "GPS Longitude"}.issubset(columns):
                header_row = row_number
                break # found the header row
        else:
            raise ValueError("GPS header was not found")
    
    # read the remaining rows into a data frame(table)
    df = pd.read_csv(file_path, sep=",", skiprows=header_row, usecols=["GPS Latitude", "GPS Longitude"])

    # convert coordinates from strings to numbers using to_numeric (float 64, whole numbers are int 64)
    # coerce turns anything that is not a number into NaN
    df["GPS Latitude"] = pd.to_numeric(df["GPS Latitude"], errors="coerce")
    df["GPS Longitude"] = pd.to_numeric(df["GPS Longitude"], errors="coerce")

    # remove rows that have no coordinates (have values that are NaN)
    df = df.dropna(subset=["GPS Latitude", "GPS Longitude"]).copy()

    # combine the latitude and longitude lists and store as a paired list
    gps_coordinates = list(zip(df["GPS Latitude"], df["GPS Longitude"]))

    return gps_coordinates
    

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

def calculate_segment_distances(xy_points):
    """ 
    Returns list of distances between two consecutive track points 
    for each of the points
    """
    distances = []

    for i in range(len(xy_points) - 1):
        distances.append(
            distance(xy_points[i], xy_points[i + 1])
        )

    return distances


def calculate_cornering_speed_limits(curvatures, friction_coefficient=1.5, maximum_vehicle_speed=40.0):
    """
    Returns the maximum allowable speed at each point in m/s.
    """

    gravity = 9.81

    # Maximum sideways acceleration the tires can produce
    maximum_lateral_acceleration = friction_coefficient * gravity

    speed_limits = []

    for curvature in curvatures:
        if abs(curvature) < 1e-8:
            # Straight section
            speed_limit = maximum_vehicle_speed
        else:
            # vcorner = sqrt(a_lateral / curvature)
            speed_limit = math.sqrt(maximum_lateral_acceleration / abs(curvature))

            # Do not exceed the car's maximum speed
            speed_limit = min(speed_limit, maximum_vehicle_speed)

        speed_limits.append(speed_limit)

    return speed_limits

def simulate_speed(
    distances,
    cornering_speed_limits,
    maximum_acceleration=3.0,
    maximum_braking=8.0,
    iterations=3
):
    """
    Returns the actual simulated speed at every track point.
    """

    # Start by assuming the car can immediately reach
    # every cornering speed limit
    speeds = cornering_speed_limits.copy()

    for _ in range(iterations):

        # Forward pass: limit acceleration
        for i in range(len(distances)):
            current_speed = speeds[i]

            # velocity physics equation: vf = √(vi^2 +2a∆s)
            possible_next_speed = math.sqrt(current_speed ** 2 + 2 * maximum_acceleration * distances[i])

            # The next point cannot exceed either:
            # 1. the acceleration limit
            # 2. the cornering limit
            speeds[i + 1] = min(speeds[i + 1], possible_next_speed)

        # Backward pass: limit braking
        # for ( int i = arr.length-1 ; i >=0; i--)
        for i in range(len(distances) - 1, -1, -1):
            next_speed = speeds[i + 1]

            possible_current_speed = math.sqrt(next_speed ** 2 + 2 * maximum_braking * distances[i])

            speeds[i] = min(speeds[i], possible_current_speed)

    return speeds

def calculate_lap_time(speeds, distances):
    # calculates the average speed between each of the points and using distance finds the time between each of the points. 
    # Then adds the times between each point to total time. Total time = lap time.

    total_time = 0.0

    for i, segment_distance in enumerate(distances):
        start_speed = speeds[i]
        end_speed = speeds[i + 1]

        average_speed = (start_speed + end_speed) / 2 # average speed between 2 points

        if average_speed <= 0:
            raise ValueError(
                "Vehicle speed must be greater than zero."
            )

        segment_time = segment_distance / average_speed
        total_time += segment_time

    return total_time


if __name__ == "__main__":
    main()