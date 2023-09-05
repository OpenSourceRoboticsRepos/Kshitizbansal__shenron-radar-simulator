from re import A
import open3d as o3d
import os
import numpy as np
import math
import matplotlib.pyplot as plt
import pdb
from ConfigureRadar import radar
import sys

def cart2sph(x, y, z):
    hxy = np.hypot(x, y)
    r = np.hypot(hxy, z)
    el = np.arctan2(z, hxy)
    az = np.arctan2(y, x)
    return az, el, r

def sph2cart( az, el, r):
    rcos_theta = r * np.cos(el)
    x = rcos_theta * np.cos(az)
    y = rcos_theta * np.sin(az)
    z = r * np.sin(el)
    return x, y, z

class Sceneset():

    """
    Class with all the functions to modify OSM scenario and thus generate the points for radar heatmap
    """
    def __init__(self, pc, sim_config):
        self.points_3D = pc
        self.rad_scene = self.points_3D
        self.config = sim_config
        pass

    def removeocclusion(self, radar):

        row = np.where(self.points_3D.any(axis=1))[0]
        self.points_3D = self.points_3D[row, :]

        # to reduce volume to 100x150x25, else voxel filter too big
        rowx = np.where((self.points_3D[:, 0] < 50) & (self.points_3D[:, 0] > -50))  # x limits
        self.points_3D = self.points_3D[rowx, :].squeeze(0)
        rowy = np.where((self.points_3D[:, 1] < 150) & (self.points_3D[:, 1] > 0))  # y limits
        self.points_3D = self.points_3D[rowy,:].squeeze(0)
        rowz = np.where((self.points_3D[:, 2] < 5) & (self.points_3D[:, 2] > -2)) #z limits
        self.points_3D = self.points_3D[rowz,:].squeeze(0)
        rowx = []
        rowy = []
        rowz = []

        self.rad_scene = self.points_3D
        sph_v = np.zeros((self.points_3D.shape[0], 3))
        sph_v[:, 0], sph_v[:, 1], sph_v[:, 2] = cart2sph(self.points_3D[:, 0]-radar.center[0], self.points_3D[:, 1]-radar.center[1], self.points_3D[:, 2]-radar.elv)
        sphlim = np.array([np.min(sph_v, axis=0), np.max(sph_v, axis=0)]) # limits in all three dimensions in the spherical coordinates


        pcd2 = o3d.geometry.PointCloud()
        pcd2.points = o3d.utility.Vector3dVector(self.rad_scene[:, 0:3])
        # o3d.visualization.draw_geometries([pcd2])
        

        # convert the point cloud into a grid of 0s and 1s
        # define voxel size of the grid
        phi_res = radar.voxel_phi / 180 * math.pi
        theta_res = radar.voxel_theta / 180 * math.pi
        rho_res = radar.voxel_rho

        sph_m_phi = np.arange(sphlim[0, 0], sphlim[1, 0] + phi_res,phi_res) + phi_res
        sph_m_theta = np.arange( sphlim[0, 1], sphlim[1, 1] + theta_res, theta_res) + theta_res
        sph_m_rho = np.arange(sphlim[0, 2], sphlim[1, 2] + rho_res, rho_res) + rho_res
        sph_m_size = [len(sph_m_phi), len(sph_m_theta), len(sph_m_rho)]
        sph_m = np.zeros(sph_m_size)
        vel_m = np.zeros(sph_m_size)
        mtl_m = np.zeros(sph_m_size)

        phi_m_idx = np.round_((sph_v[:, 0] - sphlim[0, 0]) / phi_res)  # +1
        theta_m_idx = np.round_((sph_v[:, 1] - sphlim[0, 1]) / theta_res)  # +1
        rho_m_idx = np.round_((sph_v[:, 2] - sphlim[0, 2]) / rho_res)  # +1
        for k_pt in range(0, len(self.points_3D)):
            sph_m[int(phi_m_idx[k_pt]), int(theta_m_idx[k_pt]), int(rho_m_idx[k_pt])] = 1
            vel_m[int(phi_m_idx[k_pt]), int(theta_m_idx[k_pt]), int(rho_m_idx[k_pt])] = self.points_3D[k_pt, 3]
            mtl_m[int(phi_m_idx[k_pt]), int(theta_m_idx[k_pt]), int(rho_m_idx[k_pt])] = self.points_3D[k_pt, 4]

        visible_sph_m = np.zeros(sph_m.shape)
        visible_vel_m = np.zeros(vel_m.shape)
        visible_mtl_m = np.zeros(mtl_m.shape)
        for kphi in range(0, sph_m_size[0]):
            for ktheta in range(0, sph_m_size[1]):
                if sph_m[kphi, ktheta, :].any() > 0:
                    krho = np.where(sph_m[kphi, ktheta, :] > 0)[0][0]
                    visible_sph_m[kphi, ktheta, krho] = sph_m[kphi, ktheta, krho]
                    visible_vel_m[kphi, ktheta, krho] = vel_m[kphi, ktheta, krho]
                    visible_mtl_m[kphi, ktheta, krho] = mtl_m[kphi, ktheta, krho]

        visible_sph_m_idx = np.where(visible_sph_m)
        # sph_v_idx = []
        sph_v_idx = np.array([visible_sph_m_idx[0], visible_sph_m_idx[1], visible_sph_m_idx[2]]).T  # np.unravel_index( visible_sph_m_idx, sph_m_size)
        visible_vel_v = visible_vel_m[visible_sph_m_idx]
        visible_mtl_v = visible_mtl_m[visible_sph_m_idx]
        visible_sph_v = np.array([sph_m_phi[sph_v_idx[:, 0]], sph_m_theta[sph_v_idx[:, 1]], sph_m_rho[sph_v_idx[:, 2]]]).T

        visible_cart_v = np.zeros(visible_sph_v.shape)
        [visible_cart_v[:, 0], visible_cart_v[:, 1], visible_cart_v[:, 2]] = sph2cart(visible_sph_v[:, 0], visible_sph_v[:, 1], visible_sph_v[:, 2])
        self.rad_scene = np.vstack((visible_cart_v[:, :].T, visible_vel_v, visible_mtl_v)).T+np.hstack((radar.center, radar.elv, np.array([0, 0])))
        

        # pcd2 = o3d.geometry.PointCloud()
        # pcd2.points = o3d.utility.Vector3dVector(self.rad_scene[:, 0:3])
        
        # o3d.visualization.draw_geometries([pcd2])
        

        # ground_refl = np.vstack((visible_cart_v[:, :].T, visible_vel_v, visible_mtl_v)).T+np.array(radar.center + [1] + [0, 0])
        # self.rad_scene = np.append(self.rad_scene, ground_refl*np.array([1, 1, -1, 1, 1]), axis=0)

    def removeocclusion_hiddenpoint(self, radar):
        row = np.where(self.points_3D.any(axis=1))[0]
        self.points_3D = self.points_3D[row, :]

        # to reduce volume to 100x150x25, else voxel filter too big
        rowx = np.where((self.points_3D[:, 0] < 50) & (self.points_3D[:, 0] > -50))  # x limits
        self.points_3D = self.points_3D[rowx, :].squeeze(0)
        rowy = np.where((self.points_3D[:, 1] < 150) & (self.points_3D[:, 1] > 0))  # y limits
        self.points_3D = self.points_3D[rowy,:].squeeze(0)
        rowz = np.where((self.points_3D[:, 2] < 5) & (self.points_3D[:, 2] > -2)) #z limits
        self.points_3D = self.points_3D[rowz,:].squeeze(0)
        rowx = []
        rowy = []
        rowz = []

        self.rad_scene = self.points_3D
        vel = self.points_3D[:,3]
        mtl = self.points_3D[:,4]

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(self.rad_scene[:, 0:3])
        # o3d.visualization.draw_geometries([pcd])


        diameter = np.linalg.norm(
            np.asarray(pcd.get_max_bound()) - np.asarray(pcd.get_min_bound()))

        print("Define parameters used for hidden_point_removal",diameter)
        camera = [radar.center[0], radar.center[1], radar.elv]
        radius = 10000
        # pdb.set_trace()
        print("Get all points that are visible from given view point")
        try:
            _, pt_map = pcd.hidden_point_removal(camera, radius)
        except Exception as e:
            pt_map = np.arange(self.points_3D.shape[0])
            print(e)

        
        self.rad_scene = np.hstack((np.array(pcd.points)[pt_map],vel[pt_map,None],mtl[pt_map,None]))
        
        print(f"Number of points in point cloud = {self.rad_scene.shape[0]}")
        vel = self.rad_scene[:,3]
        mtl = self.rad_scene[:,4]
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(self.rad_scene[:, 0:3])
        pcd_tree = o3d.geometry.KDTreeFlann(pcd)
        downpcd = pcd.voxel_down_sample(voxel_size=0.05)
        valid_points= np.zeros((1,5))
        for point in range(0,len(np.asarray(downpcd.points))):
            [_, idx,_] = pcd_tree.search_knn_vector_3d(downpcd.points[point], 1)
            valid_point = np.concatenate((np.array(pcd.points)[idx].T,vel[idx,None],mtl[idx,None]),axis=0).flatten()
            valid_points = np.concatenate((valid_points,[valid_point]),axis=0)
        valid_points=np.delete(valid_points,0,axis=0)    
        self.rad_scene = valid_points
        print(f"Number of points after downsampling = {self.rad_scene.shape[0]}")

        # print(f"Number of points in point cloud = {self.rad_scene.shape[0]}")
        # # downsample_ind = np.random.choice(self.rad_scene.shape[0], round(0.25*self.rad_scene.shape[0]))
        # try:
        #     downsample_ind = np.random.choice(self.rad_scene.shape[0], 4000) ## need to fix this by breaking the number of points in heatmapgen
        #     self.rad_scene = self.rad_scene[downsample_ind,:]
        # except Exception as e:
        #     pass


        
        # print(f"Number of points after downsampling = {self.rad_scene.shape[0]}")

        # pcd2 = o3d.geometry.PointCloud()
        # pcd2.points = o3d.utility.Vector3dVector(self.rad_scene[:, 0:3])
        # o3d.visualization.draw_geometries([pcd2])
        # sys.exit()

    def specularpoints(self, radar):

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(self.rad_scene[:, 0:3])

        pcd.estimate_normals( search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=10, max_nn=10))
        # o3d.visualization.draw_geometries([pcd])

        # plt.figure()
        # pcd = o3d.geometry.PointCloud()
        # pcd.points = o3d.utility.Vector3dVector(self.rad_scene)
        # o3d.visualization.draw_geometries([pcd])
        # plt.title('Estimated Normals of Point Cloud')

        x = np.array(pcd.points)[:, 0]
        y = np.array(pcd.points)[:, 1]
        z = np.array(pcd.points)[:, 2]
        u = np.array(pcd.normals)[:, 0]
        v = np.array(pcd.normals)[:, 1]
        w = np.array(pcd.normals)[:, 2]
        
        angles = np.arccos(np.sum(np.array(pcd.normals)[:, 0: 3]*((np.array([x, y, z])-np.hstack((radar.center, radar.elv)).reshape((3, 1))).T /np.linalg.norm(np.array([x, y, z])-np.hstack((radar.center, radar.elv)).reshape((3, 1)), axis=0)[:, np.newaxis]), axis=1))
        spec_mask = self.rad_scene

        rho = np.linalg.norm(spec_mask[:, 0:3] - np.hstack((radar.center, radar.elv)), axis=1)
        theta = math.pi / 2 - np.arctan(((spec_mask[:, 0] - radar.center[0]) / (spec_mask[:, 1] - radar.center[1])))
        elev_angle = np.arccos((spec_mask[:, 2] - radar.elv)/rho)
        speed = self.rad_scene[:, 3]  # 0.05&5 , 0.1&300

        loss_att,_,_ = get_loss(self.rad_scene, rho, elev_angle , angles, radar, self.config, no_material=False)

        return rho, theta, loss_att, speed, angles

def get_loss(points, rho, elev_angle, angles, radar, config, no_material = False):
    '''
    Note: angles should be used for power calculation as it is in reflecting surface coordinate system while theta is in radar coordinate system

    Implemement power conservation here:
    P_inc = P_return(rough_loss^2 + S^2) + P_trans
    P_scatter = P_return*S^2
    P_return = P_inc * R^2  (R -> reflection co-eff from fresnel equations)

    S = sqrt(1 - rough_loss^2)

    
    R_TE = cos(incd_angle) - sqrt(perm - sin(incd_angle)^2) / cos(incd_angle) + sqrt(perm - sin(incd_angle)^2)
    R_TM = perm*cos(incd_angle) - sqrt(perm - sin(incd_angle)^2) / perm*cos(incd_angle) + sqrt(perm - sin(incd_angle)^2)
    R^2 = (R_TE^2 + R_TM^2)/2

    Scatter_loss = R^2 * S^2 = R^2 * (1- rough_loss^2)
    rough_loss = exp(-0.5((4*pi*std_rough*cos(inc_angle)/lambda)^2))

    backscatter_lobe_loss = E_so^2 * (lobe_frac*cos(incd_angle)^2*alpha_R + (1-lobe_frac))
    '''

    # standard deviation of surface roughness
    unlabel_roughness = 0
    wood_roughness = 0.0017 #1.7mm
    conc_roughness = 0.0017 #1.7mm
    human_roughness = 0.01 # 100um
    metal_roughness = 0.00005 # 100um 
    
    roughness = np.array([unlabel_roughness,wood_roughness,conc_roughness,human_roughness,metal_roughness])

    unlabel_perm = 1
    wood_perm = 2 
    conc_perm = 5.24 
    human_perm = 1#15 
    metal_perm = 100000
    
    permittivity = np.array([unlabel_perm,wood_perm,conc_perm,human_perm,metal_perm])

    scat_normalization = 1/1.09*np.ones((len(angles),)) #*(1/0.10229) #####?????????#### this should bring the Eso^2 #####?????????####
    lobe_frac = config["LOBE_FRAC"] # ratio of energy in main_lobe/back_scatter_lobe
    spec_lobe_exp = config["SPEC_LOBE_EXP"] #lobe exponential along specular direction

    K_sq = 3282 # Gt Pt #####?????????#### is this from the peak amplitude calculation #####?????????####

    voxel_theta = np.deg2rad(config["VOXEL_THETA"])
    voxel_phi = np.deg2rad(config["VOXEL_PHI"])
    

    tx_dist_loss_exponent = 2
    rx_dist_loss_exponent = 0

    spec_angle_thresh = 2*np.pi/180#*(1/rho)

    P_incident = np.power(rho,2) * np.sin(elev_angle) * voxel_phi * voxel_theta * (1/np.power(rho,tx_dist_loss_exponent)) * K_sq 

    material = np.array(points[:,4])
    material = np.asarray(material, dtype = 'int')
    # material[:] = 3

    #Material dependent qualtities

    R_TE_sq = np.power(((abs(np.cos(angles)) - np.sqrt(permittivity[material] - np.power(np.sin(angles),2)))/(abs(np.cos(angles)) + np.sqrt(permittivity[material] - np.power(np.sin(angles),2)))),2)
    R_TM_sq = np.power(((permittivity[material]*abs(np.cos(angles)) - np.sqrt(permittivity[material] - np.power(np.sin(angles),2)))/(permittivity[material]*abs(np.cos(angles)) + np.sqrt(permittivity[material] - np.power(np.sin(angles),2)))),2)
    R_sq = R_TE_sq #0.5 * (R_TE_sq + R_TM_sq)
    rough_sq = np.exp(-0.5*np.power(4*np.pi*roughness[material]*abs(np.cos(angles))*radar.f/radar.c,2))
 
    # if len(rough_sq[abs(angles) < spec_angle_thresh])!=0:
    #     print(f"Materials = {np.unique(material)}")
    #     print(f"R value max= {np.max(rough_sq[abs(angles) < spec_angle_thresh])}; average = {np.mean(rough_sq[abs(angles) < spec_angle_thresh])}")

    S_sq = 1 - rough_sq # Scattering coefficient = P_scat/P_reflec
    P_reflected = P_incident * R_sq
    P_scat = P_reflected * S_sq
    P_scat_lobe = scat_normalization*(lobe_frac * np.power(abs(np.cos(angles)),2*spec_lobe_exp) + (1-lobe_frac))
    P_scat = P_scat * np.power(P_scat_lobe,2) #lobe shape is for amplitude, need to square for power

    P_spec = P_reflected * rough_sq 
    P_spec = P_spec * np.ones((len(angles),)) * (abs(angles) < spec_angle_thresh) # specular reflection only if angle < 2 degrees

    if not config["USE_SPEC"]:
        P_spec = np.zeros((len(angles),))

    elif not config["USE_DIFF"]:
        
        P_scat = np.zeros((len(angles),))

    elif not config["USE_SPEC"] and not config["USE_DIFF"]:
        print("Both Scatter and specular can't be false")
        AssertionError

    P_spec = P_spec *4*100*25/9
    P_scat = P_scat *100*25/9

    loss = P_spec + P_scat
    # loss = loss * 2**7.2

    return loss, P_scat, P_spec


if __name__ == '__main__':
    pass
    
