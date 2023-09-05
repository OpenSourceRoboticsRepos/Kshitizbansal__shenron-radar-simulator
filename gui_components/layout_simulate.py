# Dash dependencies
import plotly.express as px
import plotly.graph_objects as go
import plotly.subplots as sub
import dash
from dash import dcc
from dash import html
import dash_bootstrap_components as dbc
from dash.dependencies import Input, Output, State

# Define the options for the dropdown list
dropdown_options = [
    {'label': 'Specular Only', 'value': 'spec'},
    {'label': 'Diffused Only', 'value': 'diff'},
    {'label': 'Use Both', 'value': 'both'}
]


layout = dbc.Container(
    [
        dbc.Row([
            dbc.Col([
                html.Div([
                    html.H2('Input File path for simulation'),
                    html.Div([
                        html.Label('Input Folder Path'),
                        dcc.Input(id='input-folder', type='text', placeholder='Enter LiDAR folder path'),
                        # html.Button('Load File', id='load-file-button', n_clicks=0)
                    ], className='column'),
                    html.Div([
                        html.Label('Output Folder Path'),
                        dcc.Input(id='output-folder', type='text', placeholder='Enter Output folder'),
                        # html.Button('Load File', id='load-file-button', n_clicks=0)
                    ], className='column')
                ], className='row'),
                html.Br(),
                html.Div([
                    html.H5("Configuration"),
                    dbc.Button("Load Config", id="load-config", color="secondary", style={"margin": "5px"},
                               n_clicks=0),
                    html.Div(id='config-file-text')
                ]),
                html.Hr(),
                html.Div([
                        dbc.Row([
                            dbc.Col([
                                html.Label('Min Range X: '),
                                dcc.Input(id='min-range-x', type='number', placeholder=-10, value=-10),
                            ]),
                            dbc.Col([
                                html.Label('Max Range  X: '),
                                dcc.Input(id='max-range-x', type='number', placeholder=10, value=10),
                            ]),
                        ]),
                        dbc.Row([
                            dbc.Col([
                                html.Label('Min Range Y: '),
                                dcc.Input(id='min-range-y', type='number', placeholder=0, value=0),
                            ]),
                            dbc.Col([
                                html.Label('Max Range  Y: '),
                                dcc.Input(id='max-range-y', type='number', placeholder=30, value=30),
                            ]),
                        ]),
                        dbc.Row([
                            dbc.Col([
                                html.Label('Min Range Z: '),
                                dcc.Input(id='min-range-z', type='number', placeholder=-2, value=-2),
                            ]),
                            dbc.Col([
                                html.Label('Max Range Z: '),
                                dcc.Input(id='max-range-z', type='number', placeholder=2, value=2),
                            ]),
                        ]),
                        dbc.Row([
                            dbc.Col([
                                html.Label('Voxel Theta: '),
                                dcc.Input(id='voxel-theta', type='number', placeholder=2.0, value=2.0),
                            ]),
                            dbc.Col([
                                html.Label('VOXEL PHI: '),
                                dcc.Input(id='voxel-phi', type='number', placeholder=2.0, value=2.0),
                            ]),
                        ]),
                        dbc.Row([
                            dbc.Col([
                                html.Label('Lobe Fraction: '),
                                dcc.Input(id='lobe-frac', type='number', placeholder=0.9, value=0.9),
                            ]),
                            dbc.Col([
                                html.Label('SPECULAR LOBE EXPONENT: '),
                                dcc.Input(id='spec-lobe-exp', type='number', placeholder=4, value=4),
                            ]),
                        ]),
                    ]),
                html.Hr(),
                html.Div([
                    html.Label('Select Reflection Property to be Used:'),
                    dcc.Dropdown(
                        id='refl-prop-select',
                        options=dropdown_options,
                        value='both'  # Default selected option
                    ),
                    # html.Div(id='output-div')
                ]),
                html.Hr(),
                html.Div([
                    html.H5("Commands"),
                    dbc.Button("Simulate", id="simulate-radar", color="primary", style={"margin": "5px"},
                               n_clicks=0),
                    
                ]),
                html.Hr(),
                html.Div(id='simulator-text')

            ], width=5),
        ]),
    ],
    fluid=True
)

