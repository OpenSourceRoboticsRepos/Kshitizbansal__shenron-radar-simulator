# -*- coding: utf-8 -*-
"""
Created on Wed Apr  7 16:00:26 2021

@author: ksban
"""

# Dash dependencies
import plotly.express as px
import plotly.graph_objects as go
import plotly.subplots as sub
import dash
from dash import dcc
from dash import html
import dash_bootstrap_components as dbc
from dash.dependencies import Input, Output, State

# GUI components
from gui_components import layout_simulate, layout_visualize
from gui_components.transform_utils import polar_to_cart

# This file specific dependencies
import yaml
import sys
import json
sys.path.append("./src")

import scipy.io as sio
import numpy as np

# Other shenron code files
from lidar import run_lidar

app = dash.Dash(external_stylesheets=[dbc.themes.MINTY])
server = app.server

sim_config = None

app.layout = html.Div([
                html.H2("SHENRON : Radar simulation"),
                html.H5("WCSNG"),
                html.Hr(),
                dcc.Tabs(id='tabs', value='tab1', children=[
                    dcc.Tab(label='Simulate', value='tab1'),
                    dcc.Tab(label='Visualize', value='tab2')
                ]),
                html.Div(id='tab-content')
        ])
app.validation_layout = [app.layout,layout_simulate.layout, layout_visualize.layout]

@app.callback(
    Output('config-file-text', 'children'),
    [Input('load-config', 'n_clicks'),],
)
def load_config(n_clicks):
    global sim_config
    if n_clicks > 0:
        with open('simulator_configs.yaml', 'r') as f:
            sim_config = yaml.safe_load(f)

        if sim_config == None:
            return html.Pre(f"Error in configuration")
        else:
            return html.Pre(f"{json.dumps(sim_config, indent=2)}", style={'width': '400px', 'height': '200px'})


@app.callback(
    Output('config-file-text', 'children', allow_duplicate=True),
    [Input('min-range-x', 'value'),
    Input('max-range-x', 'value'),
    Input('min-range-y', 'value'),
    Input('max-range-y', 'value'),
    Input('min-range-z', 'value'),
    Input('max-range-z', 'value'),
    Input('voxel-theta', 'value'),
    Input('voxel-phi', 'value'),
    Input('lobe-frac', 'value'),
    Input('spec-lobe-exp', 'value'),
    Input('refl-prop-select', 'value')],
    prevent_initial_call=True
)
def update_config(minx,maxx,miny,
    maxy,minz,maxz,
    v_theta,v_phi, lobe_frac,
    spec_lobe_exp, refl_prop):
    global sim_config

    sim_config["RANGE_MIN"][0] = minx
    sim_config["RANGE_MAX"][0] = maxx
    sim_config["RANGE_MIN"][1] = miny
    sim_config["RANGE_MAX"][1] = maxy
    sim_config["RANGE_MIN"][2] = minz
    sim_config["RANGE_MAX"][2] = maxz

    sim_config["VOXEL_THETA"] = v_theta
    sim_config["VOXEL_PHI"] = v_phi

    sim_config["LOBE_FRAC"] = lobe_frac
    sim_config["SPEC_LOBE_EXP"] = spec_lobe_exp

    if refl_prop=="both":
        sim_config["USE_SPEC"] = True
        sim_config["USE_DIFF"] = True
    
    elif refl_prop=="spec":
        sim_config["USE_SPEC"] = True
        sim_config["USE_DIFF"] = False

    elif refl_prop=="diff":
        sim_config["USE_SPEC"] = False
        sim_config["USE_DIFF"] = True

    return html.Pre(f"{json.dumps(sim_config, indent=2)}", style={'width': '400px', 'height': '200px'})

@app.callback(
    Output('simulator-text', 'children'),
    [Input('simulate-radar', 'n_clicks'),],
    [State('input-folder', 'value'),
     State('output-folder', 'value')]
)
def simulate(n_clicks, input_folder, output_folder):
    global sim_config
    if n_clicks > 0:
        if sim_config is None:
            return html.Pre("Please load the configuration file")
        elif input_folder is None:
            return html.Pre("Please enter the input folder path")
        elif output_folder is None:
            return html.Pre("Please enter the output folder path")
        else:
            print("Simulating")
            sim_config["PATHS"]["LIDAR_PATH"] = input_folder
            sim_config["PATHS"]["OUT_PATH"] = output_folder
            # try:
            if sim_config["INPUT"] == "lidar":
                run_lidar(sim_config)
            elif sim_config["INPUT"] == "osm":
                run_osm()
            else:
                return html.Pre("Incorrect input in config")
            # except Exception as e:
            #     return html.Pre(f"Error in simulation: {e}")
            return html.Pre(f"Simulation Complete")



@app.callback(
    [Output('lidar-point-cloud', 'children'),
    Output('radar-image', 'children'),],
    [Input('tabs', 'value'),
    Input('plot-lidar-button', 'n_clicks'),
    Input('plot-radar-button', 'n_clicks'),],
    [State('lidar-file', 'value'),
     State('radar-file', 'value')]
)
def render_content(tab, lidar_clicks, radar_clicks, lidar_file, radar_file):
    lidar_return = None
    radar_return = None
    if tab == 'tab2':
        if lidar_clicks>0 and lidar_file:
            try:
                point_cloud = np.load(lidar_file)
                x = point_cloud[:, 0]
                y = point_cloud[:, 1]
                z = point_cloud[:, 2]
                mask = (x>-20)*(x<20)*(y>-2)*(y<2)*(z>-1)*(z<30)
                x = x[mask]
                y = y[mask]
                z = z[mask]
                
                fig = {
                    'data': [
                        go.Scatter3d(
                            x=-x,
                            y=y,
                            z=z,
                            mode='markers',
                            marker=dict(
                                size=2,
                                color=z,
                                colorscale='Viridis',
                                opacity=0.8
                            )
                        )
                    ],
                    'layout': go.Layout(
                        title='LiDAR Point Cloud',
                        scene=dict(
                            xaxis=dict(title='X'),
                            yaxis=dict(title='Y'),
                            zaxis=dict(title='Z'),
                            camera=dict(
                                eye=dict(x=0, y=1, z=0),  # Adjust the values as needed
                                center=dict(x=0, y=0, z=0),
                                up=dict(x=0, y=0, z=1)  # This defines the topdown view
                            ),
                        ),
                        height = 500,
                        width = 500,
                    )
                }
                lidar_return = dcc.Graph(figure=fig)
                # return dcc.Graph(figure=fig)
            except Exception as e:
                lidar_return = html.Div(f"Error loading LiDAR file: {str(e)}")
        else:
            lidar_return = html.Div("Please enter a LiDAR file path.")

        if radar_clicks>0 and radar_file:
            try:
                adc = sio.loadmat(radar_file)
                adc_data = adc["adc_data"]

                adc_data = adc_data[0,:,:]

                rangefft = np.fft.fft(adc_data,256,1)
                anglefft = np.fft.fftshift(np.fft.fft(rangefft,256,0),0)

                anglefft_cart = abs(polar_to_cart(anglefft.T,limit=50,out_pixels=256))

                x_values = np.linspace(-25,25,256)
                y_values = np.linspace(0,50,256)
                figure={
                    'data': [go.Heatmap(z=(np.flipud(anglefft_cart)), x=x_values, y=y_values)],
                    'layout': go.Layout(
                        title='Heatmap',
                        xaxis=dict(title='X (m)'),
                        yaxis=dict(title='Y (m)'),
                        height = 500,
                        width = 500,
                    )
                }
                radar_return = dcc.Graph(figure=figure)
            except Exception as e:
                radar_return = html.Div(f"Error loading radar file: {str(e)}")
        else:
            radar_return = html.Div("Please enter an radar file path.")
    # else:
    #     return html.Div("Invalid tab selection.")

    return [lidar_return, radar_return]


@app.callback(
    Output('tab-content', 'children'),
    [Input('tabs', 'value')],
)
def render_content(tab):
    if tab == 'tab1':
        return layout_simulate.layout
    elif tab == 'tab2':
        return layout_visualize.layout
    else:   
        return html.Div("Invalid tab selection.")

if __name__ == '__main__':

    try:  # wrapping this, since a forum post said it may be deprecated at some point.
        app.title = "SHENRON: Radar Simulator"
    except:
        print("Could not set the page title!")
    app.run_server(debug=False)

    