# Dash dependencies
import plotly.express as px
import plotly.graph_objects as go
import plotly.subplots as sub
import dash
from dash import dcc
from dash import html
import dash_bootstrap_components as dbc
from dash.dependencies import Input, Output, State

layout = dbc.Container( 
        [
            dbc.Row([
                dbc.Col([
                    html.Div([
                        html.H2('Plot Lidar and Radar'),
                        html.Div([
                            html.Label('LiDAR File Path'),
                            dcc.Input(id='lidar-file', type='text', placeholder='Enter LiDAR file path'),
                            html.Button('Plot Lidar', id='plot-lidar-button', n_clicks=0)
                        ], className='column'),
                        html.Div([
                            html.Label('Radar File Path'),
                            dcc.Input(id='radar-file', type='text', placeholder='Enter radar file path'),
                            html.Button('Plot Radar', id='plot-radar-button', n_clicks=0)
                        ], className='column')
                    ], className='row')
                ], width=True),

                dbc.Col([
                    html.Div(id='lidar-point-cloud'),
                ], width=True), 
                dbc.Col([
                    html.Div(id='radar-image'),
                ], width=True),
            ])
        ], fluid=True
)
        