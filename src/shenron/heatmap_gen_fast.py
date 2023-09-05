import numpy as np
import matplotlib.pyplot as plt
from matplotlib import cm
from mat4py import loadmat
import math
from mpl_toolkits.mplot3d import axes3d, Axes3D
import time
import scipy.io as sio
import pdb
import torch
from pynvml import *

def get_gpu_id_most_avlbl_mem():

    nvmlInit()

    deviceCount = nvmlDeviceGetCount()
    free = []
    for i in range(deviceCount):
        h = nvmlDeviceGetHandleByIndex(i)
        info = nvmlDeviceGetMemoryInfo(h)
        free.append(info.free)
    free = np.array(free)


    return np.argmax(free), np.max(free)

def heatmap_gen(rho, theta, loss, speed, radar, plot_fig, return_power):
    start = time.time()
    range_res = radar.c / (2 * radar.B)
    max_range = range_res * radar.N_sample

    Ts = 1 / radar.samp_rate
    t = np.arange(0, radar.chirpT, Ts)
    tau_resolution = 1 / radar.B
    k = radar.B / radar.chirpT
    x = np.exp(1j * 2 * np.pi * (radar.f + 0.5 * k * t) * t)


    _lambda = radar.c / radar.f
    sRx = _lambda / 2
    _lambda = radar.c / radar.f

    # Declare if we should use cpu or cuda
    gpu_id, _ = get_gpu_id_most_avlbl_mem()
    
    device = torch.device(f'cuda:{gpu_id}' if torch.cuda.is_available() else 'cpu')
    
    print(f"------- Using {device}:{gpu_id} -------") 

    # beamforming_vector_constant = np.zeros((radar.nRx,rho.shape[0]))
    delta = torch.zeros((radar.nRx,rho.shape[0]),device= device)

    ##Noise
  
    signal_Noisy = radar.get_noise()

    ##initialising on torch
    loss = torch.tensor(loss*(1 / rho ** 2), device=device).float()
    rho = torch.tensor(rho, device=device).float()
    signal_Noisy = torch.tensor(signal_Noisy, device=device)
    theta = torch.tensor(theta, device=device).float()
    speed = torch.tensor(speed, device=device).float()
    t = torch.tensor(t, device=device).float()

    torch.set_printoptions(precision=10)
    if radar.doppler_mode:
        measurement = np.zeros((radar.chirps, radar.nRx, radar.N_sample), dtype="complex128")  # doppler,AoA,range
        # start = time.time()
        for chirp in range(radar.chirps):
            tau = 2 * (rho / radar.c + chirp * (radar.chirp_rep) * speed / radar.c)
           
            for i in range(radar.nRx):
                delta[i,:] = i * sRx * torch.sin(np.pi / 2 - theta) / radar.c

            beamforming_vector = torch.exp(1j*2*np.pi*(radar.f*delta[:,:,None] - 0.5*k*delta[:,:,None]**2 - k*tau[None,:,None]*delta[:,:,None] + k*delta[:,:,None]@t[None,None,:])) #(80xN)

            dechirped = torch.exp((1j * 2 * np.pi) *(radar.f * tau[:,None] + k * tau[:,None]@t[None,:] - 0.5 * k * tau[:,None]**2))
           
            loss_factor = (torch.sqrt(loss)[:,None]) ## from network

            signal_single_antenna = loss_factor*dechirped # (Nx256)

            signal = beamforming_vector*signal_single_antenna[None,:,:] # (80x256)

            signal = torch.squeeze(torch.sum(signal,1))

            adc_sampled = torch.sqrt(torch.tensor(radar.gain * _lambda ** 2 / (4 * np.pi) ** 3)) * signal
            adc_sampled = adc_sampled + signal_Noisy
            
            adc_sampled = adc_sampled.cpu().numpy()

            measurement[chirp, :, :] = adc_sampled

        del rho
        del loss
        del speed
        del theta
        del t
        del dechirped
        del beamforming_vector
        del signal
        del signal_single_antenna
        with torch.cuda.device(f'cuda:{gpu_id}'):
            torch.cuda.empty_cache()

        return measurement
  
if __name__ == '__main__':
    radar = radar()
    radar.chirps = 1
    radar.center = np.array([0.0, 0.0])  # center of radar
    radar.elv = np.array([0.0])

    



