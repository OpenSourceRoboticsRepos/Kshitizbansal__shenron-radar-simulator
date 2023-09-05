import sys
import os
sys.path.append("../")
import numpy as np
from ConfigureRadar import radar
from shenron.Sceneset import *
from shenron.heatmap_gen_fast import *
from pointcloud_raytracing.pointraytrace import ray_trace
import scipy.io as sio
from lidar_utils import *
import time
import shutil
import pdb


def rotate_points(points, angle):
    rotMatrix = np.array([[np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle)), 0]
        , [- np.sin(np.deg2rad(angle)), np.cos(np.deg2rad(angle)), 0]
        , [0, 0, 1]])
    return np.matmul(points, rotMatrix)

def Cropped_forRadar(pc, veh_coord, veh_angle, radarobj, sim_config):
    """
    Removes Occlusions and calculates loss for each point
    """

    skew_pc = rotate_points(pc[:, 0:3] , veh_angle )
    skew_pc = np.vstack(((skew_pc ).T, pc[:, 3], pc[:, 5])).T  #x,y,z,speed,material
    # skew_pc = np.vstack(((skew_pc + veh_coord).T, pc[:, 3])).T  #x,y,z,speed,material
    rowy = np.where((skew_pc[:, 1] > 0.8))
    new_pc = skew_pc[rowy, :].squeeze(0)
    new_pc = new_pc[new_pc[:,4]!=0]

    new_pc = new_pc[(new_pc[:,0]<=sim_config["RANGE_MAX"][0])*(new_pc[:,0]>=sim_config["RANGE_MIN"][0])]
    new_pc = new_pc[(new_pc[:,1]<=sim_config["RANGE_MAX"][1])*(new_pc[:,1]>=sim_config["RANGE_MIN"][1])]
    new_pc = new_pc[(new_pc[:,2]<=sim_config["RANGE_MAX"][2])*(new_pc[:,2]>=sim_config["RANGE_MIN"][2])]


    simobj = Sceneset(new_pc, sim_config)
    # simobj = Sceneset(new_pc - np.append(veh_coord, [0]))
    pcd2 = o3d.geometry.PointCloud()


    [rho, theta, loss, speed, angles] = simobj.specularpoints(radarobj)
    print(f"Number of points = {rho.shape[0]}")
    return rho, theta, loss, speed, angles

def run_lidar(sim_config):

    INDOOR = sim_config["INDOOR"]

    if not INDOOR:
        
        lidar_path = sim_config["PATHS"]["LIDAR_PATH"]
        # lidar_folders = sim_config["PATHS"]["LIDAR_FOLDERS"]
        out_path = sim_config["PATHS"]["OUT_PATH"]
 
    USE_DIGITAL_TWIN = False

    print(lidar_path)
    

    
    if not INDOOR:

        input_filepath = lidar_path
        output_filepath = out_path

          

    if not os.path.exists(output_filepath):
        os.makedirs(output_filepath)

    shutil.copyfile('src/ConfigureRadar.py',f'{output_filepath}/radar_params.py')

    lidar_files = os.listdir(input_filepath)

    lidar_files.sort()
    print(lidar_files)
    
    #Lidar specific settings
    radarobj = radar(sim_config["RADAR_TYPE"])

    radarobj.center = np.array([0.0, 0.0])  # center of radar
    radarobj.elv = np.array([0.0])

    all_speeds = []

    temp_angles = []
    temp_rho = []
    for file_no, file in enumerate(lidar_files):
        
        start = time.time()
        if file.endswith('.npy'):  # .pcd
            print(file)
            

            lidar_file_path = os.path.join(f"{input_filepath}/", file)

            load_pc = np.load(lidar_file_path)

            # test = map_material(test)
            test = new_map_material(load_pc)
            
            points = np.zeros((np.shape(test)[0], 6))
            points[:, [0, 1, 2]] = test[:, [0, 2, 1]]

            """
            points mapping
            +ve ind 0 == right
            +ve ind 1 == +ve depth
            +ve ind 2 == +ve height
            """

            points[:, 5] = test[:, 3]
            
            ### for carla lidar permute axis
            # points = np.zeros((np.shape(test)[0], 6))
            # points[:, [0, 1, 2]] = load_pc[:, [0, 1, 2]]
            # points[:, 5] = 4
            ##########

        
            Crop_rho, Crop_theta, Crop_loss, Crop_speed, Crop_angles = Cropped_forRadar(points, np.array([0, 0, 0]), 0, radarobj, sim_config)


            adc_data = heatmap_gen(Crop_rho, Crop_theta, Crop_loss, Crop_speed, radarobj, 1, 0)
            diction = {"adc_data": adc_data}
            sio.savemat(f"{output_filepath}/{file[:-4]}.mat", diction)
          
            print(f'Time: {time.time()-start}')
    # np.save("all_speeds_no_micro.npy",np.array(all_speeds))
    """ DEBUG CODE
    fig, ax = plt.subplots(1,2)
    ax[0].plot(temp_angles)
    ax[1].plot(temp_rho)
    
    plt.plot(temp_rho)
    plt.show()
    pdb.set_trace()
    """
    

if __name__ == '__main__':

    points = np.zeros((100,6))

    points[:,5] = 4
    
    points[:,0] = 1
    points[:,1] = np.linspace(0,15,100)
    
    points[:,3] = -0.5*np.cos(np.arctan2(points[:,0],points[:,1]))
    radarobj = radar('radarbook')
    # radarobj.chirps = 128
    radarobj.center = np.array([0.0, 0.0])  # center of radar
    radarobj.elv = np.array([0.0])

    Crop_rho, Crop_theta, Crop_loss, Crop_speed = Cropped_forRadar(points, np.array([0, 0, 0]), 0, radarobj)
    Crop_loss = np.ones_like(Crop_loss)
    adc_data = heatmap_gen(Crop_rho, Crop_theta, Crop_loss, Crop_speed, radarobj, 1, 0)
    diction = {"adc_data": adc_data}
    sio.savemat(f"test_pc.mat", diction)
