# You can use this file to plot the loged sensor data
# Note that you need to modify/adapt it to your own files
# Feel free to make any modifications/additions here

import matplotlib.pyplot as plt
import math
from utilities import FileReader

def plot_title(filename, kind):
    motion=filename.replace('.csv', '').split('_')[-1].capitalize()
    return kind+" ("+motion+" Motion)"

def plot_errors(filename):
    
    headers, values=FileReader(filename).read_file() 
    time_list=[]
    first_stamp=values[0][-1]
    
    for val in values:
        time_list.append((val[-1] - first_stamp)/1e9)

    for i in range(0, len(headers) - 1):
        plt.plot(time_list, [lin[i] for lin in values], label= headers[i])
    
    #plt.plot([lin[0] for lin in values], [lin[1] for lin in values])
    plt.xlabel("Time (seconds)")
    plt.ylabel("Sensor Values")
    plt.title(plot_title(filename, "Odometry" if "odom" in filename else "IMU Readings"))
    plt.legend()
    plt.grid()
    plt.show()

def plot_laser(filename):

    # FileReader can't parse the bracketed ranges list, so read the first scan directly
    with open(filename, 'r') as file:
        next(file)
        ranges_str, rest = file.readline().split(']')

    ranges=[float(r) for r in ranges_str.strip('[ ').split(',')]
    angle_increment=float(rest.split(',')[1])

    x_list=[]
    y_list=[]
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        x_list.append(r*math.cos(i*angle_increment))
        y_list.append(r*math.sin(i*angle_increment))

    plt.scatter(x_list, y_list, s=5, label="LiDAR Points")
    plt.scatter(0, 0, color="red", label="Robot")
    plt.xlabel("X (m)")
    plt.ylabel("Y (m)")
    plt.title(plot_title(filename, "LiDAR Scan"))
    plt.legend()
    plt.axis("equal")
    plt.grid()
    plt.show()
    
import argparse

if __name__=="__main__":

    parser = argparse.ArgumentParser(description='Process some files.')
    parser.add_argument('--files', nargs='+', required=True, help='List of files to process')
    
    args = parser.parse_args()
    
    print("plotting the files", args.files)

    filenames=args.files
    for filename in filenames:
        if "laser" in filename:
            plot_laser(filename)
        else:
            plot_errors(filename)
