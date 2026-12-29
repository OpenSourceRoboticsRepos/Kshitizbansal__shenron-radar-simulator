"""Reflection model written twice, independently of the authors' file.

paper(): equations (1)-(3) and Table I of the article.
code():  the formulas of src/shenron/Sceneset.py::get_loss, with switches for each deviation.
Materials: 1 wood, 2 concrete, 3 human, 4 metal.  Power per lidar point before the 1/rho^2 of the path.
"""
import numpy as np

NAMES = {1: "wood", 2: "concrete", 3: "human", 4: "metal"}
WAVELENGTH = 3e8 / 77e9
EPS_TABLE = np.array([1, 2, 5.24, 2, 1e5])
SIGMA_TABLE = np.array([0, 1.7e-3, 1.7e-3, 1e-4, 5e-5])
EPS_CODE = np.array([1, 2, 5.24, 1, 1e5])
SIGMA_CODE = np.array([0, 1.7e-3, 1.7e-3, 1e-2, 5e-5])
INCIDENT = 3282 * np.deg2rad(2.0) ** 2


def fresnel_te(eps, angle):
    """Power reflection coefficient, TE polarisation (the one that the code uses)."""
    cosine, root = np.abs(np.cos(angle)), np.sqrt(eps - np.sin(angle) ** 2)
    return ((cosine - root) / (cosine + root)) ** 2


def paper(angle, material, lobe=0.9, alpha=4):
    """Return (specular, scattered) from the equations of the article, unit incident power."""
    gamma2 = fresnel_te(EPS_TABLE[material], angle)
    rough = 4 * np.pi * SIGMA_TABLE[material] * np.abs(np.cos(angle)) / WAVELENGTH
    ratio2 = np.exp(-0.5 * rough ** 2) ** 2
    lobe2 = lobe * np.cos(angle) ** (2 * alpha) + (1 - lobe)
    folded = np.minimum(angle, np.pi - angle)
    return gamma2 * ratio2 * (folded < np.deg2rad(2)), gamma2 * (1 - ratio2) * lobe2


def code(angle, material, elevation=np.pi / 2, oriented=False, human_eps=None,
         human_sigma=None, lobe_power=2, lobe=0.9, alpha=4):
    """Return (specular, scattered) as get_loss computes them; the switches repair one point each."""
    eps, sigma = EPS_CODE.copy(), SIGMA_CODE.copy()
    if human_eps is not None:
        eps[3] = human_eps
    if human_sigma is not None:
        sigma[3] = human_sigma
    if oriented:
        angle = np.minimum(angle, np.pi - angle)
    reflected = INCIDENT * np.sin(elevation) * fresnel_te(eps[material], angle)
    ratio = np.exp(-0.5 * (4 * np.pi * sigma[material] * np.abs(np.cos(angle)) / WAVELENGTH) ** 2)
    shape = (lobe * np.abs(np.cos(angle)) ** (2 * alpha) + 1 - lobe) / 1.09
    specular = reflected * ratio * (np.abs(angle) < np.deg2rad(2)) * 4 * 100 * 25 / 9
    return specular, reflected * (1 - ratio) * shape ** lobe_power * 100 * 25 / 9
