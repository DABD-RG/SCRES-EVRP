#!/usr/bin/env python3
"""
COMBINED EV ROUTE OPTIMIZER (DC-PREFERRING VERSION)
- All methods (MILP, ALNS, MMACO) give preference to DC charging stations.
- If DC stations exist, they are selected before AC stations.
- Otherwise, behaviour unchanged.
"""

# ============================
# INSTALL DEPENDENCIES (for Jupyter; comment out if running as script)
# ============================
# !pip install osmnx networkx pandas numpy pulp folium polyline googlemaps requests scikit-learn matplotlib shapely geopy tabulate aiohttp nest_asyncio

import subprocess
import sys

def install_package(package):
    subprocess.check_call([sys.executable, "-m", "pip", "install", package])

try:
    import nest_asyncio
    nest_asyncio.apply()
except ImportError:
    install_package("nest_asyncio")
    import nest_asyncio
    nest_asyncio.apply()

# Import all required packages
try:
    import os
    import math
    import time
    import hashlib
    import itertools
    import random
    import asyncio
    import aiohttp
    import copy
    from dataclasses import dataclass
    from typing import List, Tuple, Dict, Optional, Set, Any
    from pathlib import Path
    from datetime import datetime, timedelta
    import numpy as np
    import pandas as pd
    import networkx as nx
    import osmnx as ox
    import folium
    import polyline
    import googlemaps
    import requests
    import pulp as pl
    from sklearn.neighbors import KDTree
    import concurrent.futures
    from geopy.distance import geodesic
    from itertools import cycle
    from shapely.geometry import Point, LineString
    import shutil
    from tabulate import tabulate
except ImportError as e:
    print(f"Missing package: {e}")
    packages = [
        "osmnx", "networkx", "pandas", "numpy", "pulp", "folium",
        "polyline", "googlemaps", "requests", "scikit-learn",
        "matplotlib", "shapely", "geopy", "tabulate", "aiohttp"
    ]
    for pkg in packages:
        try:
            install_package(pkg)
        except:
            pass
    # Re-import after installation
    import os, math, time, hashlib, itertools, random, asyncio, aiohttp, copy
    from dataclasses import dataclass
    from typing import List, Tuple, Dict, Optional, Set, Any
    from pathlib import Path
    from datetime import datetime, timedelta
    import numpy as np
    import pandas as pd
    import networkx as nx
    import osmnx as ox
    import folium
    import polyline
    import googlemaps
    import requests
    import pulp as pl
    from sklearn.neighbors import KDTree
    import concurrent.futures
    from geopy.distance import geodesic
    from itertools import cycle
    from shapely.geometry import Point, LineString
    import shutil
    from tabulate import tabulate

# ============================
# CONFIGURATION
# ============================
# GOOGLE_MAPS_API_KEY = "AIzaSyBticiMIDk9CWwL320Ui-WXOZiYEIfIxb4"
# OPENWEATHER_API_KEY = "d2ca913aba357671ad74187e735f75bb"
# OCM_API_KEY = "bf4b48c0-2f8e-4243-9bcd-057bb4c5b594"
MAP_FILENAME = ""
SOURCE_LOCATION = "kottayam, Kerala, India"
DEST_LOCATION = "Vagamon, Kerala, India"
MIN_CHARGE_TO_VISIT = 1.0   # kWh
BASE_DIR = Path(os.path.dirname(os.path.abspath(__file__)))
OUTPUT_DIR = BASE_DIR / "ev_optimizer_results"
OUTPUT_DIR.mkdir(exist_ok=True)

G_NETWORK = None

def get_or_load_graph(north=None, south=None, east=None, west=None):
    global G_NETWORK
    
    # If we already have a loaded graph and no specific bounds were requested, return it
    if G_NETWORK is not None and north is None:
        return G_NETWORK
        
    print("\n[INIT] Checking road network...")
    
    if os.path.exists(MAP_FILENAME):
        if G_NETWORK is None:
            print(f"Loading local map file: {MAP_FILENAME} (INTO MEMORY)...")
            try:
                G_NETWORK = ox.load_graphml(MAP_FILENAME)
                print(f"  Loaded graph with {G_NETWORK.number_of_nodes()} nodes and {G_NETWORK.number_of_edges()} edges")
                nodes_with_elevation = sum(1 for _, data in G_NETWORK.nodes(data=True) if 'elevation' in data)
                print(f"  Nodes with elevation data: {nodes_with_elevation}")
                if nodes_with_elevation == 0:
                    print("  Warning: No elevation data found. Adding default values...")
                    for node in G_NETWORK.nodes:
                        G_NETWORK.nodes[node]['elevation'] = 0
            except Exception as e:
                print(f"Error loading local graph: {e}")
                G_NETWORK = None
        if north is None:
            return G_NETWORK
            
    # If the local file doesn't exist, OR specific bounds were requested, download dynamically
    try:
        print("\n[INIT] Map file not found or dynamic bounds requested. Fetching from OpenStreetMap...")
        
        # Default bounds (Kottayam to Vagamon approx) if none provided
        if north is None:
            north, south, east, west = 9.75, 9.50, 77.00, 76.45
            
        # Add a much smaller 2km buffer to the bounding box to prevent Out Of Memory on small servers
        buffer_deg = 2 / 111.0
        n, s, e, w = north + buffer_deg, south - buffer_deg, east + buffer_deg, west - buffer_deg
        
        # OSMnx 2.0 expects bbox=(left, bottom, right, top) -> (west, south, east, north)
        print(f"  Fetching OSM graph for bounds: W:{w:.4f}, S:{s:.4f}, E:{e:.4f}, N:{n:.4f}")
        G = None
        endpoints = [
            'https://overpass-api.de/api',
            'https://lz4.overpass-api.de/api',
            'https://overpass.kumi.systems/api',
            'https://z.overpass-api.de/api'
        ]
        
        for ep in endpoints:
            try:
                ox.settings.overpass_endpoint = ep
                print(f"    Trying Overpass endpoint: {ep}")
                G = ox.graph_from_bbox((w, s, e, n), network_type='drive')
                print(f"  Successfully fetched graph with {G.number_of_nodes()} nodes and {G.number_of_edges()} edges")
                break
            except Exception as e:
                print(f"      Failed with {ep}: {e}")
                
        if G is None:
            raise Exception("All Overpass API endpoints failed. Please check your network or try a smaller region.")
        print("  Adding default elevation values (0m)...")
        for node in G.nodes:
            G.nodes[node]['elevation'] = 0
            
        # If this is the initial boot load, save it globally
        if G_NETWORK is None:
            G_NETWORK = G
            
        return G
    except Exception as e:
        print(f"Error dynamically fetching graph: {e}")
        return None

# ============================
# VEHICLE MODEL SELECTION
# ============================
VEHICLE_MODELS = {
    "default": {
        "battery_capacity_kwh": 24.0,
        "initial_soc": 0.9,
        "min_soc": 0.2,
        "arrival_reserve_kwh": 2.0,
        "mass_kg": 1500.0,
        "frontal_area_m2": 2.5,
        "drag_coefficient": 0.28,
        "rolling_resistance_dry": 0.012,
        "rolling_resistance_wet": 0.015,
        "drivetrain_efficiency": 0.92,
        "regen_efficiency": 0.70,
        "regen_cap_factor": 0.8,
        "max_power_kw": 150.0,
        "auxiliary_power_kw": 1.0,
        "min_speed_mps": 1.0,
        "wheelbase_m": 2.5,
        "cg_height_m": 0.5,
        "rear_axle_distance_m": 1.5,
        "friction_coefficient": 0.8,
        "deccel_threshold": -0.3,
        "max_charge_rate_kw": 50.0,
        "charge_efficiency": 0.95,
        "max_ac_charge_rate_kw": 22.0,
        "max_dc_charge_rate_kw": 150.0,
        "ac_charge_efficiency": 0.95,
        "dc_charge_efficiency": 0.92
    },
    "Nissan Leaf": {
        "battery_capacity_kwh": 14.0,
        "initial_soc": 0.9,
        "min_soc": 0.2,
        "arrival_reserve_kwh": 2.0,
        "mass_kg": 1580.0,
        "frontal_area_m2": 2.4,
        "drag_coefficient": 0.28,
        "rolling_resistance_dry": 0.012,
        "rolling_resistance_wet": 0.015,
        "drivetrain_efficiency": 0.92,
        "regen_efficiency": 0.70,
        "regen_cap_factor": 0.8,
        "max_power_kw": 110.0,
        "auxiliary_power_kw": 1.0,
        "min_speed_mps": 1.0,
        "wheelbase_m": 2.7,
        "cg_height_m": 0.5,
        "rear_axle_distance_m": 1.6,
        "friction_coefficient": 0.8,
        "deccel_threshold": -0.3,
        "max_charge_rate_kw": 50.0,
        "charge_efficiency": 0.95,
        "max_ac_charge_rate_kw": 6.6,
        "max_dc_charge_rate_kw": 50.0,
        "ac_charge_efficiency": 0.90,
        "dc_charge_efficiency": 0.92
    },
    "Tesla Model 3": {
        "battery_capacity_kwh": 75.0,
        "initial_soc": 0.9,
        "min_soc": 0.2,
        "arrival_reserve_kwh": 2.0,
        "mass_kg": 1847.0,
        "frontal_area_m2": 2.22,
        "drag_coefficient": 0.23,
        "rolling_resistance_dry": 0.012,
        "rolling_resistance_wet": 0.015,
        "drivetrain_efficiency": 0.95,
        "regen_efficiency": 0.75,
        "regen_cap_factor": 0.8,
        "max_power_kw": 283.0,
        "auxiliary_power_kw": 1.0,
        "min_speed_mps": 1.0,
        "wheelbase_m": 2.875,
        "cg_height_m": 0.5,
        "rear_axle_distance_m": 1.7,
        "friction_coefficient": 0.8,
        "deccel_threshold": -0.3,
        "max_charge_rate_kw": 250.0,
        "charge_efficiency": 0.95,
        "max_ac_charge_rate_kw": 11.5,
        "max_dc_charge_rate_kw": 250.0,
        "ac_charge_efficiency": 0.95,
        "dc_charge_efficiency": 0.94
    },
    "Hyundai Kona Electric": {
        "battery_capacity_kwh": 64.0,
        "initial_soc": 0.9,
        "min_soc": 0.2,
        "arrival_reserve_kwh": 2.0,
        "mass_kg": 1685.0,
        "frontal_area_m2": 2.3,
        "drag_coefficient": 0.29,
        "rolling_resistance_dry": 0.012,
        "rolling_resistance_wet": 0.015,
        "drivetrain_efficiency": 0.93,
        "regen_efficiency": 0.72,
        "regen_cap_factor": 0.8,
        "max_power_kw": 150.0,
        "auxiliary_power_kw": 1.0,
        "min_speed_mps": 1.0,
        "wheelbase_m": 2.6,
        "cg_height_m": 0.5,
        "rear_axle_distance_m": 1.55,
        "friction_coefficient": 0.8,
        "deccel_threshold": -0.3,
        "max_charge_rate_kw": 100.0,
        "charge_efficiency": 0.95,
        "max_ac_charge_rate_kw": 7.2,
        "max_dc_charge_rate_kw": 100.0,
        "ac_charge_efficiency": 0.91,
        "dc_charge_efficiency": 0.93
    },
    "Tata Tiago EV": {
        "battery_capacity_kwh": 24.0,
        "initial_soc": 0.5,
        "min_soc": 0.2,
        "arrival_reserve_kwh": 2.0,
        "mass_kg": 1100.0,
        "frontal_area_m2": 2.1,
        "drag_coefficient": 0.32,
        "rolling_resistance_dry": 0.012,
        "rolling_resistance_wet": 0.015,
        "drivetrain_efficiency": 0.92,
        "regen_efficiency": 0.70,
        "regen_cap_factor": 0.8,
        "max_power_kw": 45.0,
        "auxiliary_power_kw": 0.8,
        "min_speed_mps": 1.0,
        "wheelbase_m": 2.4,
        "cg_height_m": 0.5,
        "rear_axle_distance_m": 1.4,
        "friction_coefficient": 0.8,
        "deccel_threshold": -0.3,
        "max_charge_rate_kw": 25.0,
        "charge_efficiency": 0.95,
        "max_ac_charge_rate_kw": 7.2,
        "max_dc_charge_rate_kw": 25.0,
        "ac_charge_efficiency": 0.90,
        "dc_charge_efficiency": 0.92
    },
    "Tata Nexon EV": {
        "battery_capacity_kwh": 45.2,
        "initial_soc": 0.5,
        "min_soc": 0.2,
        "arrival_reserve_kwh": 2.0,
        "mass_kg": 1400.0,
        "frontal_area_m2": 2.4,
        "drag_coefficient": 0.29,
        "rolling_resistance_dry": 0.012,
        "rolling_resistance_wet": 0.015,
        "drivetrain_efficiency": 0.93,
        "regen_efficiency": 0.70,
        "regen_cap_factor": 0.8,
        "max_power_kw": 95.0,
        "auxiliary_power_kw": 1.0,
        "min_speed_mps": 1.0,
        "wheelbase_m": 2.5,
        "cg_height_m": 0.5,
        "rear_axle_distance_m": 1.5,
        "friction_coefficient": 0.8,
        "deccel_threshold": -0.3,
        "max_charge_rate_kw": 50.0,
        "charge_efficiency": 0.95,
        "max_ac_charge_rate_kw": 7.2,
        "max_dc_charge_rate_kw": 50.0,
        "ac_charge_efficiency": 0.90,
        "dc_charge_efficiency": 0.92
    },
    "MG ZS EV": {
        "battery_capacity_kwh": 50.3,
        "initial_soc": 0.5,
        "min_soc": 0.2,
        "arrival_reserve_kwh": 2.0,
        "mass_kg": 1620.0,
        "frontal_area_m2": 2.5,
        "drag_coefficient": 0.28,
        "rolling_resistance_dry": 0.012,
        "rolling_resistance_wet": 0.015,
        "drivetrain_efficiency": 0.94,
        "regen_efficiency": 0.72,
        "regen_cap_factor": 0.8,
        "max_power_kw": 130.0,
        "auxiliary_power_kw": 1.2,
        "min_speed_mps": 1.0,
        "wheelbase_m": 2.6,
        "cg_height_m": 0.5,
        "rear_axle_distance_m": 1.6,
        "friction_coefficient": 0.8,
        "deccel_threshold": -0.3,
        "max_charge_rate_kw": 100.0,
        "charge_efficiency": 0.95,
        "max_ac_charge_rate_kw": 11.0,
        "max_dc_charge_rate_kw": 100.0,
        "ac_charge_efficiency": 0.91,
        "dc_charge_efficiency": 0.93
    }
}

SELECTED_VEHICLE_MODEL = "Nissan Leaf"

# ============================
# VEHICLE CONFIGURATION
# ============================
@dataclass
class VehicleConfig:
    battery_capacity_kwh: float = 24.0
    initial_soc: float = 0.9
    min_soc: float = 0.2
    arrival_reserve_kwh: float = 2.0
    mass_kg: float = 1500.0
    frontal_area_m2: float = 2.5
    drag_coefficient: float = 0.28
    rolling_resistance_dry: float = 0.012
    rolling_resistance_wet: float = 0.015
    drivetrain_efficiency: float = 0.92
    regen_efficiency: float = 0.70
    regen_cap_factor: float = 0.8
    max_power_kw: float = 150.0
    auxiliary_power_kw: float = 1.0
    min_speed_mps: float = 1.0
    wheelbase_m: float = 2.5
    cg_height_m: float = 0.5
    rear_axle_distance_m: float = 1.5
    friction_coefficient: float = 0.8
    deccel_threshold: float = -0.3
    max_charge_rate_kw: float = 50.0
    charge_efficiency: float = 0.95
    max_ac_charge_rate_kw: float = 22.0
    max_dc_charge_rate_kw: float = 150.0
    ac_charge_efficiency: float = 0.95
    dc_charge_efficiency: float = 0.92
    lighting_config: List[Dict] = None
    audio_config: Dict = None
    climate_config: Dict = None

    def __post_init__(self):
        if self.lighting_config is None:
            self.lighting_config = [{"power": 50, "count": 4}, {"power": 10, "count": 10}]
        if self.audio_config is None:
            self.audio_config = {"power": 200, "max_volume": 100}
        if self.climate_config is None:
            self.climate_config = {"base_power": 1000, "load_factor": 100, "cabin_temp": 22}

if SELECTED_VEHICLE_MODEL in VEHICLE_MODELS:
    VEHICLE = VehicleConfig(**VEHICLE_MODELS[SELECTED_VEHICLE_MODEL])
else:
    print(f"Warning: Unknown vehicle model '{SELECTED_VEHICLE_MODEL}'. Using default.")
    VEHICLE = VehicleConfig()

# ============================
# MILP PARAMETERS
# ============================
MILP_TIME_LIMIT = 300
MAX_TRAVEL_TIME_HOURS = 10.0
MAX_STATION_VISITS = 3
STATION_VISIT_PENALTY = 0.1
MAX_DETOUR_RATIO = 1.5
MIN_CHARGING_TIME = 0.25
MAX_BATTERY_CAPACITY = VEHICLE.battery_capacity_kwh
INITIAL_SOC = VEHICLE.initial_soc
MIN_SOC = VEHICLE.min_soc
ARRIVAL_RESERVE = VEHICLE.arrival_reserve_kwh
MAX_DETOUR_RADIUS_KM = 20.0
TECH_TYPES = ['AC', 'DC']
COST_PER_KWH = 10
QUEUE_TIME_H = 0.1
SERVICE_TIME_H = 0.083
MAX_DETOUR_KM = 5.0

# ============================
# OPTIMIZATION WEIGHTS
# ============================
OPTIMIZATION_WEIGHTS = {
    "energy":    {"energy_weight": 0.6, "distance_weight": 0.1, "time_weight": 0.2, "charge_weight": 0.1},
    "distance":  {"energy_weight": 0.1, "distance_weight": 0.6, "time_weight": 0.2, "charge_weight": 0.1},
    "time":      {"energy_weight": 0.2, "distance_weight": 0.1, "time_weight": 0.6, "charge_weight": 0.1},
    "balanced":  {"energy_weight": 0.4, "distance_weight": 0.2, "time_weight": 0.3, "charge_weight": 0.1 / 83.0}
}

TECH_COMPATIBILITY = {
    'AC': [VEHICLE.ac_charge_efficiency, VEHICLE.max_ac_charge_rate_kw],
    'DC': [VEHICLE.dc_charge_efficiency, VEHICLE.max_dc_charge_rate_kw]
}

# ============================
# ELEVATION & ENERGY FUNCTIONS (unchanged)
# ============================
def calculate_bearing(coord1, coord2):
    lat1, lon1 = math.radians(coord1[0]), math.radians(coord1[1])
    lat2, lon2 = math.radians(coord2[0]), math.radians(coord2[1])
    d_lon = lon2 - lon1
    x = math.sin(d_lon) * math.cos(lat2)
    y = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(d_lon)
    initial_bearing = math.atan2(x, y)
    return (math.degrees(initial_bearing) + 360) % 360

def calculate_air_density(temperature_celsius, pressure_pa):
    R = 287.05
    T_kelvin = temperature_celsius + 273.15
    return pressure_pa / (R * T_kelvin)

def calculate_rolling_resistance_force(mass, g, C_rr, elevation1, elevation2, distance):
    if distance == 0:
        return 0, 0
    elevation_change = elevation2 - elevation1
    angle = math.atan2(elevation_change, distance)
    normal_force = mass * g * math.cos(angle)
    return C_rr * normal_force, angle

def calculate_grade_resistance_force(mass, g, elevation1, elevation2, distance):
    if distance == 0:
        return 0
    elevation_change = elevation2 - elevation1
    angle = math.atan2(elevation_change, distance)
    return mass * g * math.sin(angle)

def calculate_aerodynamic_drag_force(air_density, frontal_area, drag_coefficient, velocity, wind_speed, wind_direction, vehicle_direction):
    angle_diff = abs(wind_direction - vehicle_direction) % 360
    if angle_diff > 180:
        angle_diff = 360 - angle_diff
    wind_component = wind_speed * math.cos(math.radians(angle_diff))
    effective_velocity = velocity + wind_component if angle_diff < 90 else velocity - wind_component
    return 0.5 * air_density * frontal_area * drag_coefficient * effective_velocity**2

# ============================
# REAL-TIME TRAFFIC SERVICE (unchanged)
# ============================
class RealTimeTrafficService:
    def __init__(self, api_key):
        self.api_key = api_key
        self.cache = {}
        self.cache_duration = 300

    async def _fetch_realtime_speed(self, session, orig_coord, dest_coord, departure_time=None):
        time_key = "now" if departure_time is None else departure_time
        cache_key = (orig_coord, dest_coord, time_key)
        if cache_key in self.cache:
            cached_time, cached_val = self.cache[cache_key]
            if departure_time is None and (time.time() - cached_time < self.cache_duration):
                return cached_val
            elif departure_time is not None:
                return cached_val

        url = "https://maps.googleapis.com/maps/api/distancematrix/json"
        params = {
            "origins": f"{orig_coord[0]},{orig_coord[1]}",
            "destinations": f"{dest_coord[0]},{dest_coord[1]}",
            "key": self.api_key,
            "traffic_model": "best_guess"
        }
        if departure_time is None:
            params["departure_time"] = "now"
        else:
            params["departure_time"] = departure_time

        async with session.get(url, params=params) as response:
            data = await response.json()
            try:
                if data["status"] == "OK":
                    element = data["rows"][0]["elements"][0]
                    if element["status"] == "OK":
                        travel_time = element["duration_in_traffic"]["value"]
                        distance = element["distance"]["value"]
                        speed = distance / travel_time if travel_time > 0 else -1
                        if departure_time is None:
                            self.cache[cache_key] = (time.time(), speed)
                        else:
                            self.cache[cache_key] = (None, speed)
                        return speed
            except Exception as e:
                print(f"Error fetching traffic data: {e}")
        return -1

    async def _fetch_all_speeds_async(self, path_nodes, graph, departure_time=None):
        async with aiohttp.ClientSession() as session:
            tasks = []
            for i in range(len(path_nodes) - 1):
                u, v = path_nodes[i], path_nodes[i+1]
                orig_coord = (graph.nodes[u]['y'], graph.nodes[u]['x'])
                dest_coord = (graph.nodes[v]['y'], graph.nodes[v]['x'])
                tasks.append(self._fetch_realtime_speed(session, orig_coord, dest_coord, departure_time))
            return await asyncio.gather(*tasks)

    def fetch_all_speeds(self, path_nodes, graph, departure_time=None):
        return asyncio.run(self._fetch_all_speeds_async(path_nodes, graph, departure_time))

# ============================
# WEATHER SERVICE (unchanged)
# ============================
class WeatherService:
    def __init__(self, api_key):
        self.api_key = api_key
        self.cache = {}

    def get_weather(self, lat, lon):
        cache_key = f"{lat:.4f},{lon:.4f}"
        if cache_key in self.cache:
            cached_time, cached_data = self.cache[cache_key]
            if time.time() - cached_time < 600:
                return cached_data
        try:
            url = "https://api.openweathermap.org/data/2.5/weather"
            params = {'lat': lat, 'lon': lon, 'appid': self.api_key, 'units': 'metric'}
            response = requests.get(url, params=params, timeout=10)
            if response.status_code == 200:
                data = response.json()
                weather_main = data['weather'][0]['main'].lower()
                is_wet = 'rain' in weather_main or 'drizzle' in weather_main or 'snow' in weather_main
                weather_data = {
                    'temperature_c': data['main']['temp'],
                    'pressure_pa': data['main']['pressure'] * 100,
                    'humidity': data['main']['humidity'],
                    'wind_speed_mps': data['wind']['speed'],
                    'wind_direction_deg': data['wind'].get('deg', 0),
                    'road_condition': 'wet' if is_wet else 'dry',
                    'is_wet': is_wet
                }
                self.cache[cache_key] = (time.time(), weather_data)
                return weather_data
        except Exception as e:
            print(f"Weather API error: {e}")
        return {'temperature_c': 25.0, 'pressure_pa': 101325.0, 'humidity': 60.0,
                'wind_speed_mps': 3.0, 'wind_direction_deg': 0, 'road_condition': 'dry', 'is_wet': False}

# ============================
# ENERGY CALCULATOR (unchanged)
# ============================
class EnergyCalculator:
    def __init__(self, vehicle_config, weather_service):
        self.vehicle = vehicle_config
        self.weather_service = weather_service
        self.g = 9.81

    def calculate_edge_energy_simplified(self, u, v, G, weather_data, previous_speed=0, override_speed=None):
        length = 0.0
        speed_mps = 50 * 1000 / 3600
        elev_u = G.nodes[u].get('elevation', 0)
        elev_v = G.nodes[v].get('elevation', 0)

        try:
            edge_data = list(G[u][v].values())[0]
            length = edge_data.get('length', 0)
            if override_speed is not None:
                speed_mps = override_speed
            else:
                speed_kph = edge_data.get('speed_kph', 50)
                speed_mps = speed_kph * 1000 / 3600
        except KeyError:
            coord_u = (G.nodes[u]['y'], G.nodes[u]['x'])
            coord_v = (G.nodes[v]['y'], G.nodes[v]['x'])
            length = geodesic(coord_u, coord_v).meters
        except Exception as e:
            print(f"Error calculating edge energy for {u}->{v}: {e}")

        if length == 0:
            return {'energy_kwh': 0, 'travel_time_s': 0, 'distance_m': 0,
                    'regen_energy_kwh': 0, 'elevation_change': 0,
                    'next_speed': previous_speed, 'raw_energy_kwh': 0,
                    'force_components': {}}

        travel_time = length / speed_mps if speed_mps > 0 else float('inf')
        acceleration = (speed_mps - previous_speed) / travel_time if travel_time > 0 else 0

        C_rr = self.vehicle.rolling_resistance_wet if weather_data['is_wet'] else self.vehicle.rolling_resistance_dry

        F_rr, angle = calculate_rolling_resistance_force(self.vehicle.mass_kg, self.g, C_rr, elev_u, elev_v, length)
        F_grade = calculate_grade_resistance_force(self.vehicle.mass_kg, self.g, elev_u, elev_v, length)

        coord_u = (G.nodes[u]['y'], G.nodes[u]['x'])
        coord_v = (G.nodes[v]['y'], G.nodes[v]['x'])
        vehicle_direction = calculate_bearing(coord_u, coord_v)

        air_density = calculate_air_density(weather_data['temperature_c'], weather_data['pressure_pa'])
        F_drag = calculate_aerodynamic_drag_force(
            air_density, self.vehicle.frontal_area_m2,
            self.vehicle.drag_coefficient, speed_mps,
            weather_data['wind_speed_mps'],
            weather_data['wind_direction_deg'],
            vehicle_direction
        )

        F_inertia = self.vehicle.mass_kg * acceleration
        total_force = F_rr + abs(F_grade) + F_drag + max(0, F_inertia)
        energy_joules = total_force * length
        energy_kwh = energy_joules / (3.6e6 * self.vehicle.drivetrain_efficiency)
        aux_energy_kwh = self.vehicle.auxiliary_power_kw * (travel_time / 3600)

        regen_energy_kwh = 0
        if length > 0 and elev_v - elev_u < 0:
            sin_theta = -(elev_v - elev_u) / math.sqrt(length**2 + (elev_v - elev_u)**2)
            potential_energy_joules = self.vehicle.mass_kg * self.g * sin_theta * length
            regen_energy_joules = potential_energy_joules * self.vehicle.regen_efficiency
            regen_energy_kwh = min(regen_energy_joules / 3.6e6, self.vehicle.regen_cap_factor * energy_kwh)

        total_energy = max(0, energy_kwh + aux_energy_kwh - regen_energy_kwh)

        return {
            'energy_kwh': total_energy,
            'travel_time_s': travel_time,
            'distance_m': length,
            'regen_energy_kwh': regen_energy_kwh,
            'elevation_change': elev_v - elev_u,
            'next_speed': speed_mps,
            'raw_energy_kwh': energy_kwh + aux_energy_kwh,
            'force_components': {'F_rr': F_rr, 'F_grade': F_grade, 'F_drag': F_drag, 'F_inertia': F_inertia}
        }

    def calculate_path_energy_detailed(self, path_nodes, G, weather_data, edge_speeds=None):
        per_edge_energy = []
        per_edge_time = []
        per_edge_distance = []
        per_edge_regen = []
        per_edge_elev_change = []
        cumulative_energy = [0.0]
        cumulative_time = [0.0]
        prev_speed = 0

        for i in range(len(path_nodes) - 1):
            u, v = path_nodes[i], path_nodes[i + 1]
            if edge_speeds is not None and i < len(edge_speeds) and edge_speeds[i] > 0:
                override_speed = edge_speeds[i]
            else:
                override_speed = None
            edge = self.calculate_edge_energy_simplified(
                u, v, G, weather_data, prev_speed, override_speed=override_speed
            )
            per_edge_energy.append(edge['energy_kwh'])
            per_edge_time.append(edge['travel_time_s'])
            per_edge_distance.append(edge['distance_m'])
            per_edge_regen.append(edge['regen_energy_kwh'])
            per_edge_elev_change.append(edge['elevation_change'])
            cumulative_energy.append(cumulative_energy[-1] + edge['energy_kwh'])
            cumulative_time.append(cumulative_time[-1] + edge['travel_time_s'])
            prev_speed = edge['next_speed'] if override_speed is None else override_speed

        total_energy = cumulative_energy[-1]
        total_raw = sum(per_edge_energy) + sum(per_edge_regen)
        total_regen = sum(per_edge_regen)
        total_uphill = sum(max(ec, 0) for ec in per_edge_elev_change)
        total_downhill = -sum(min(ec, 0) for ec in per_edge_elev_change)

        return {
            'per_edge_energy': per_edge_energy,
            'per_edge_time': per_edge_time,
            'per_edge_distance': per_edge_distance,
            'per_edge_regen': per_edge_regen,
            'per_edge_elev_change': per_edge_elev_change,
            'cumulative_energy': cumulative_energy,
            'cumulative_time': cumulative_time,
            'total_energy_kwh': total_energy,
            'total_time_h': cumulative_time[-1] / 3600,
            'total_regen_kwh': total_regen,
            'uphill_elevation_m': total_uphill,
            'downhill_elevation_m': total_downhill,
            'regen_percentage': (total_regen / total_raw * 100) if total_raw > 0 else 0
        }

# ============================
# PATH FINDER (unchanged)
# ============================
class PathFinder:
    ROAD_TYPE_GROUPS = [


          ['motorway', 'motorway_link', 'trunk', 'trunk_link'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary'],
    ['motorway', 'motorway_link', 'trunk', 'primary', 'secondary'],
    ['motorway', 'motorway_link', 'trunk', 'primary', 'secondary', 'tertiary'],
    ['motorway', 'motorway_link', 'trunk', 'primary', 'secondary', 'tertiary', 'unclassified'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'secondary'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'secondary', 'unclassified'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'secondary', 'tertiary'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'secondary', 'tertiary', 'unclassified'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'unclassified'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'tertiary'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'tertiary', 'unclassified'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link', 'tertiary'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link', 'tertiary', 'unclassified'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'tertiary', 'tertiary_link', 'unclassified'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'tertiary', 'tertiary_link'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link', 'tertiary', 'tertiary_link'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link', 'unclassified'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link', 'tertiary', 'unclassified'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link', 'tertiary', 'tertiary_link', 'unclassified'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link', 'tertiary', 'tertiary_link', 'unclassified', 'residential'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link', 'tertiary', 'tertiary_link', 'unclassified', 'residential', 'living_street'],
    ['motorway', 'motorway_link', 'trunk', 'trunk_link', 'primary', 'primary_link', 'secondary', 'secondary_link', 'tertiary', 'tertiary_link', 'unclassified', 'residential', 'living_street', 'service', 'road', 'track', 'yes', 'path', 'others']
]

    def __init__(self, graph):
        self.G = graph
        self.unique_paths = []
        self.path_hashes = set()

    def filter_graph_by_road_types(self, road_types):
        G_filtered = self.G.copy()
        edges_to_remove = []
        for u,v,k,data in G_filtered.edges(keys=True, data=True):
            highway = data.get('highway','')
            highway_list = highway if isinstance(highway,list) else [highway]
            if not any(h in road_types for h in highway_list):
                edges_to_remove.append((u,v,k))
        for u,v,k in edges_to_remove:
            if G_filtered.has_edge(u,v,k):
                G_filtered.remove_edge(u,v,k)
        isolated = [n for n in G_filtered.nodes if G_filtered.degree(n)==0]
        G_filtered.remove_nodes_from(isolated)
        return G_filtered

    def find_unique_paths(self, source_node, dest_node, max_paths=20):
        all_paths = []
        for road_types in self.ROAD_TYPE_GROUPS:
            try:
                Gf = self.filter_graph_by_road_types(road_types)
                if source_node not in Gf or dest_node not in Gf:
                    continue
                for weight_type in ['length', 'travel_time', 'energy_consumption']:
                    try:
                        path = nx.shortest_path(Gf, source_node, dest_node, weight=weight_type)
                        path_hash = hashlib.md5(str(path).encode()).hexdigest()
                        if path_hash not in self.path_hashes:
                            self.path_hashes.add(path_hash)
                            path_length = 0
                            for i in range(len(path)-1):
                                u,v = path[i], path[i+1]
                                if Gf.has_edge(u,v):
                                    edge_data = list(Gf[u][v].values())[0]
                                    path_length += edge_data.get('length',0)
                            path_coords = []
                            for node in path:
                                node_data = self.G.nodes[node]
                                if 'y' in node_data and 'x' in node_data:
                                    path_coords.append((node_data['y'], node_data['x']))
                            all_paths.append({
                                'id': len(all_paths),
                                'path_nodes': path,
                                'path_coords': path_coords,
                                'road_types': road_types,
                                'weight_type': weight_type,
                                'length_m': path_length,
                                'hash': path_hash
                            })
                            if len(all_paths) >= max_paths:
                                return all_paths
                    except nx.NetworkXNoPath:
                        continue
            except Exception as e:
                print(f"Error finding paths for road types {road_types}: {e}")
                continue
        self.unique_paths = all_paths
        return all_paths

# ============================
# CHARGING STATION MANAGER (unchanged but used by all)
# ============================
class ChargingStationManager:
    def __init__(self, api_key):
        self.api_key = api_key
        self.stations = []
        self.cache = {}
        self.kdtree = None

    def _parse_stations(self, data):
        stations = []
        for station in data:
            try:
                address = station.get('AddressInfo',{})
                lat = address.get('Latitude')
                lon = address.get('Longitude')
                if lat is None or lon is None:
                    continue
                connections = station.get('Connections',[])
                max_rate = 0
                tech_types = set()
                supported_techs = []
                for conn in connections:
                    power = conn.get('PowerKW',0)
                    if power > max_rate:
                        max_rate = power
                    conn_type = conn.get('ConnectionType',{}).get('Title','').upper()
                    if 'DC' in conn_type or 'CHADEMO' in conn_type or 'CCS' in conn_type:
                        tech_types.add('DC')
                        supported_techs.append('DC')
                    elif 'AC' in conn_type or 'TYPE2' in conn_type or 'J1772' in conn_type:
                        tech_types.add('AC')
                        supported_techs.append('AC')
                if not tech_types:
                    tech_types.add('AC')
                    supported_techs.append('AC')
                if max_rate == 0:
                    max_rate = 22.0
                tech_compatibility = {'AC': 1 if 'AC' in supported_techs else 0,
                                      'DC': 1 if 'DC' in supported_techs else 0}
                stations.append({
                    'id': len(stations),
                    'name': address.get('Title', f"Station {len(stations)}"),
                    'latitude': lat,
                    'longitude': lon,
                    'max_rate_kw': max_rate,
                    'tech_types': list(tech_types),
                    'supported_techs': supported_techs,
                    'tech_compatibility': tech_compatibility,
                    'cost_per_kwh': COST_PER_KWH,
                    'queue_time_h': QUEUE_TIME_H,
                    'operator': station.get('OperatorInfo',{}).get('Title','Unknown')
                })
            except Exception:
                continue
        return stations

    def fetch_stations(self, north, south, east, west, max_results=100):
        cache_key = f"{north}_{south}_{east}_{west}"
        if cache_key in self.cache:
            return self.cache[cache_key]
        try:
            url = "https://api.openchargemap.io/v3/poi"
            params = {
                'key': self.api_key,
                'boundingbox': f'({south},{west}),({north},{east})',
                'maxresults': max_results,
                'compact': 'true',
                'verbose': 'false'
            }
            headers = {'User-Agent': 'EVRouteOptimizer/1.0 (Contact: anirudh@example.com)'}
            response = requests.get(url, params=params, headers=headers, timeout=15)
            if response.status_code != 200:
                print(f"OCM API Warning: Status {response.status_code} - {response.text}")
            if response.status_code == 200:
                data = response.json()
                stations = self._parse_stations(data)
                self.cache[cache_key] = stations
                return stations
        except Exception as e:
            print(f"Error fetching charging stations: {e}")
        return []

    async def fetch_stations_async(self, north, south, east, west, max_results=100):
        cache_key = f"{north}_{south}_{east}_{west}"
        if cache_key in self.cache:
            return self.cache[cache_key]
        try:
            url = "https://api.openchargemap.io/v3/poi"
            params = {
                'key': self.api_key,
                'boundingbox': f'({south},{west}),({north},{east})',
                'maxresults': max_results,
                'compact': 'true',
                'verbose': 'false'
            }
            headers = {'User-Agent': 'EVRouteOptimizer/1.0 (Contact: anirudh@example.com)'}
            async with aiohttp.ClientSession(headers=headers) as session:
                async with session.get(url, params=params, timeout=15) as response:
                    if response.status != 200:
                        text = await response.text()
                        print(f"OCM API Async Warning: Status {response.status} - {text}")
                    if response.status == 200:
                        data = await response.json()
                        stations = self._parse_stations(data)
                        self.cache[cache_key] = stations
                        return stations
                    else:
                        return []
        except Exception as e:
            print(f"Error fetching charging stations async: {e}")
            return []

    def map_to_graph(self, G, stations):
        mapped = []
        coords = []
        for s in stations:
            try:
                node = ox.distance.nearest_nodes(G, s['longitude'], s['latitude'])
                mapped.append({**s, 'node_id': node,
                               'graph_lat': G.nodes[node].get('y', s['latitude']),
                               'graph_lon': G.nodes[node].get('x', s['longitude'])})
                coords.append([s['latitude'], s['longitude']])
            except Exception:
                continue
        self.stations = mapped
        if mapped:
            self.kdtree = KDTree(np.array(coords))
        return mapped

    def find_stations_on_path(self, path_nodes):
        path_set = set(path_nodes)
        on_path = []
        for s in self.stations:
            if s['node_id'] in path_set:
                idx = path_nodes.index(s['node_id'])
                on_path.append({**s, 'position_in_path': idx, 'distance_ratio': idx/len(path_nodes)})
        return sorted(on_path, key=lambda x: x['position_in_path'])

    def find_nearest_station_to_point(self, lat, lon, max_km=MAX_DETOUR_KM):
        if not self.stations or self.kdtree is None:
            return None
        distances, indices = self.kdtree.query([[lat, lon]], k=1)
        dist_km = distances[0][0] * 111.0
        if dist_km <= max_km:
            return self.stations[indices[0][0]]
        return None

    def find_stations_within_radius(self, lat, lon, radius_km):
        if not self.stations or self.kdtree is None:
            return []
        radius_deg = radius_km / 111.0
        indices = self.kdtree.query_radius([[lat, lon]], r=radius_deg)
        if len(indices[0]) == 0:
            return []
        return [self.stations[i] for i in indices[0]]

# ============================
# HELPER: Add detour stations to paths (unchanged)
# ============================
def add_detour_stations_to_paths(paths_with_energy, station_manager, G, energy_calc, weather_data, max_detour_km=MAX_DETOUR_KM):
    for path in paths_with_energy:
        nodes = path['path_nodes']
        path_line = LineString([(G.nodes[n]['x'], G.nodes[n]['y']) for n in nodes])
        buffer_deg = max_detour_km / 111.0
        corridor = path_line.buffer(buffer_deg)

        detour_candidates = []
        for station in station_manager.stations:
            point = Point(station['longitude'], station['latitude'])
            if not corridor.contains(point):
                continue

            min_dist = float('inf')
            nearest_node_idx = None
            for idx, node in enumerate(nodes):
                node_coord = (G.nodes[node]['y'], G.nodes[node]['x'])
                dist = geodesic(node_coord, (station['latitude'], station['longitude'])).km
                if dist < min_dist:
                    min_dist = dist
                    nearest_node_idx = idx

            if nearest_node_idx is None:
                continue

            nearest_node = nodes[nearest_node_idx]
            station_node = station['node_id']

            try:
                path_to = nx.shortest_path(G, nearest_node, station_node, weight='length')
                path_back = nx.shortest_path(G, station_node, nearest_node, weight='length')
                full_detour_nodes = path_to + path_back[1:]
            except nx.NetworkXNoPath:
                continue

            detour_energy = 0.0
            detour_time = 0.0
            detour_distance = 0.0
            for i in range(len(path_to)-1):
                u, v = path_to[i], path_to[i+1]
                edge_res = energy_calc.calculate_edge_energy_simplified(u, v, G, weather_data)
                detour_energy += edge_res['energy_kwh']
                detour_time += edge_res['travel_time_s']
                detour_distance += edge_res['distance_m']
            for i in range(len(path_back)-1):
                u, v = path_back[i], path_back[i+1]
                edge_res = energy_calc.calculate_edge_energy_simplified(u, v, G, weather_data)
                detour_energy += edge_res['energy_kwh']
                detour_time += edge_res['travel_time_s']
                detour_distance += edge_res['distance_m']

            detour_candidates.append({
                'station': station,
                'node_index': nearest_node_idx,
                'detour_energy': detour_energy,
                'detour_time': detour_time / 3600.0,
                'detour_distance': detour_distance / 1000.0,
                'is_on_path': False,
                'full_detour_nodes': full_detour_nodes,
                'insert_before': nearest_node_idx,
            })

        for s in path.get('stations_on_path', []):
            detour_candidates.append({
                'station': s,
                'node_index': s['position_in_path'],
                'detour_energy': 0.0,
                'detour_time': 0.0,
                'detour_distance': 0.0,
                'is_on_path': True,
                'full_detour_nodes': [s['node_id']],
                'insert_before': s['position_in_path'],
            })

        detour_candidates.sort(key=lambda x: x['node_index'])
        path['stop_candidates'] = detour_candidates

# ============================
# MILP OPTIMIZER (DC-preferring)
# ============================
class ComprehensiveMILPOptimizerLinear:
    def __init__(self, paths_with_energy, charging_stations, vehicle_config,
                 source_node, dest_node, weather_data, graph, station_manager, traffic_service):
        self.paths = paths_with_energy
        self.stations = charging_stations
        self.vehicle = vehicle_config
        self.source_node = source_node
        self.dest_node = dest_node
        self.weather_data = weather_data
        self.graph = graph
        self.station_manager = station_manager
        self.traffic_service = traffic_service

        self.station_by_node = {s['node_id']: s for s in charging_stations}
        self.station_ids = [s['node_id'] for s in charging_stations]
        self.path_by_id = {p['id']: p for p in paths_with_energy}

        self._prepare_path_data()

        print(f"\nMILP Optimizer initialized:")
        print(f"  Candidate paths: {len(self.paths)}")
        print(f"  Charging stations (real only): {len(self.stations)}")

    def _prepare_path_data(self):
        for path in self.paths:
            if 'stop_candidates' not in path:
                nodes = path['path_nodes']
                stations_on_path = []
                for idx, node in enumerate(nodes):
                    if node in self.station_by_node:
                        station = self.station_by_node[node].copy()
                        station['position'] = idx
                        station['position_in_path'] = idx
                        stations_on_path.append(station)
                path['stations_on_path'] = stations_on_path
                candidates = []
                for s in stations_on_path:
                    candidates.append({
                        'station': s,
                        'node_index': s['position_in_path'],
                        'detour_energy': 0.0,
                        'detour_time': 0.0,
                        'detour_distance': 0.0,
                        'is_on_path': True
                    })
                path['stop_candidates'] = candidates

            detailed = path['detailed_energy']
            path['cum_energy_kwh'] = detailed['cumulative_energy']
            path['cum_time_h'] = [t/3600 for t in detailed['cumulative_time']]

    def _energy_between_nodes(self, node_a, node_b):
        try:
            path = nx.shortest_path(self.graph, node_a, node_b, weight='length')
            total_energy = 0.0
            for i in range(len(path)-1):
                u, v = path[i], path[i+1]
                edge_data = self.graph.get_edge_data(u, v)
                if edge_data is None:
                    continue
                data = next(iter(edge_data.values()))
                total_energy += data.get('energy_consumption', 0)
            return total_energy
        except (nx.NetworkXNoPath, nx.NodeNotFound):
            return float('inf')

    def _stations_within_radius(self, node, radius_km):
        lat = self.graph.nodes[node]['y']
        lon = self.graph.nodes[node]['x']
        return self.station_manager.find_stations_within_radius(lat, lon, radius_km)

    def _extended_advanced_station_insertion(self, path, i, current_soc, max_soc=None):
        if i < 2:
            return None

        if max_soc is None:
            max_soc = self.vehicle.battery_capacity_kwh

        nodes = path['path_nodes']
        per_edge_energy = path['detailed_energy']['per_edge_energy']
        cum_energy = path['cum_energy_kwh']
        initial_soc_energy = self.vehicle.initial_soc * max_soc

        best_cost = float('inf')
        best_station = None
        best_index = None
        best_detour_energy = 0.0
        best_detour_time = 0.0
        best_detour_distance = 0.0

        alpha = 0.1
        R = MAX_DETOUR_KM
        MAX_BACK = 3

        # Check on-path stations first (with DC preference)
        for station in path.get('stations_on_path', []):
            pos = station['position_in_path']
            if pos == i-1 or pos == i:
                charge_needed = max(0, max_soc - current_soc)
                charging_time = charge_needed / station['max_rate_kw']
                total_cost = alpha * charging_time
                # DC preference: multiply by 0.95
                if 'DC' in station['tech_types']:
                    total_cost *= 0.95
                if total_cost < best_cost:
                    best_cost = total_cost
                    best_station = station['node_id']
                    best_index = i
                    best_detour_energy = 0.0
                    best_detour_time = 0.0
                    best_detour_distance = 0.0

        for station in path.get('stations_on_path', []):
            pos = station['position_in_path']
            if pos == i-2 or pos == i-1:
                charge_needed = max(0, max_soc - current_soc)
                charging_time = charge_needed / station['max_rate_kw']
                total_cost = alpha * charging_time
                if 'DC' in station['tech_types']:
                    total_cost *= 0.95
                if total_cost < best_cost:
                    best_cost = total_cost
                    best_station = station['node_id']
                    best_index = i-1
                    best_detour_energy = 0.0
                    best_detour_time = 0.0
                    best_detour_distance = 0.0

        off_path_stations = self._stations_within_radius(nodes[i], R)
        for station in off_path_stations:
            if station['node_id'] in nodes:
                continue

            for back in range(1, MAX_BACK + 1):
                p = i - back
                start_idx = p - 1
                if start_idx < 0:
                    break

                start_node = nodes[start_idx]
                end_node = nodes[p]

                soc_start = initial_soc_energy - cum_energy[start_idx]
                if soc_start <= 0:
                    continue

                energy_to_x = self._energy_between_nodes(start_node, station['node_id'])
                if energy_to_x > soc_start:
                    continue

                direct_edge_energy = per_edge_energy[p-1]
                e_detour = (self._energy_between_nodes(start_node, station['node_id']) +
                            self._energy_between_nodes(station['node_id'], end_node))
                extra = e_detour - direct_edge_energy

                try:
                    path1 = nx.shortest_path(self.graph, start_node, station['node_id'], weight='length')
                    path2 = nx.shortest_path(self.graph, station['node_id'], end_node, weight='length')
                except nx.NetworkXNoPath:
                    continue

                time1 = 0.0
                time2 = 0.0
                dist1 = 0.0
                dist2 = 0.0
                for k in range(len(path1)-1):
                    u, v = path1[k], path1[k+1]
                    edge_data = self.graph.get_edge_data(u, v)
                    if edge_data is None: continue
                    data = next(iter(edge_data.values()))
                    time1 += data.get('travel_time_s', 0)
                    dist1 += data.get('length', 0)
                for k in range(len(path2)-1):
                    u, v = path2[k], path2[k+1]
                    edge_data = self.graph.get_edge_data(u, v)
                    if edge_data is None: continue
                    data = next(iter(edge_data.values()))
                    time2 += data.get('travel_time_s', 0)
                    dist2 += data.get('length', 0)
                detour_time = time1 + time2
                detour_distance = dist1 + dist2

                soc_at_station = soc_start - energy_to_x
                charge_needed = max(0, max_soc - soc_at_station)
                charging_time = charge_needed / station['max_rate_kw']
                total_cost = extra + alpha * charging_time
                # DC preference
                if 'DC' in station['tech_types']:
                    total_cost *= 0.95
                if total_cost < best_cost:
                    best_cost = total_cost
                    best_station = station['node_id']
                    best_index = p
                    best_detour_energy = extra
                    best_detour_time = detour_time / 3600.0
                    best_detour_distance = detour_distance / 1000.0

        if best_station is None:
            return None
        return best_station, best_index, best_detour_energy, best_detour_time, best_detour_distance

    def _node_distance_km(self, node_a, node_b):
        coord_a = (self.graph.nodes[node_a]['y'], self.graph.nodes[node_a]['x'])
        coord_b = (self.graph.nodes[node_b]['y'], self.graph.nodes[node_b]['x'])
        return geodesic(coord_a, coord_b).km

    def _find_simple_station(self, path, i):
        if i < 2:
            return None

        station_nodes = list(self.station_by_node.keys())
        if not station_nodes:
            return None

        best_cost = float('inf')
        best_station = None
        best_case = None

        for x in station_nodes:
            d_i_x   = self._node_distance_km(path[i], x)
            d_i1_x  = self._node_distance_km(path[i-1], x)
            d_i2_x  = self._node_distance_km(path[i-2], x)

            if d_i_x < d_i2_x:
                cost = d_i1_x + d_i_x
                if cost < best_cost:
                    best_cost = cost
                    best_station = x
                    best_case = 1
            else:
                cost = d_i2_x + d_i1_x
                if cost < best_cost:
                    best_cost = cost
                    best_station = x
                    best_case = 2

        if best_station is None:
            return None

        insert_index = i if best_case == 1 else i-1
        return best_station, insert_index

    def get_travel_time(self, i, j):
        for path in self.paths:
            pn = path['path_nodes']
            for idx in range(len(pn)-1):
                if pn[idx] == i and pn[idx+1] == j:
                    return path['detailed_energy']['per_edge_time'][idx] / 3600.0
        return self.get_distance(i, j) / 50.0

    def get_energy_consumption(self, i, j):
        for path in self.paths:
            pn = path['path_nodes']
            for idx in range(len(pn)-1):
                if pn[idx] == i and pn[idx+1] == j:
                    return path['detailed_energy']['per_edge_energy'][idx]
        return self.get_distance(i, j) * 0.2

    def get_regen_credit(self, i, j):
        return 0.0

    def get_distance(self, i, j):
        for path in self.paths:
            pn = path['path_nodes']
            for idx in range(len(pn)-1):
                if pn[idx] == i and pn[idx+1] == j:
                    return path['detailed_energy']['per_edge_distance'][idx] / 1000.0
        return 1.0

    def build_model(self, objective_type="balanced"):
        weights = OPTIMIZATION_WEIGHTS[objective_type]
        prob = pl.LpProblem(f"EV_Path_Selection_{objective_type}", pl.LpMinimize)
        M = 1e6

        y = {p['id']: pl.LpVariable(f"y_{p['id']}", 0, 1, pl.LpBinary) for p in self.paths}
        u = {}
        delta = {}
        z = {}
        w = {}

        soc = {}
        for p in self.paths:
            pid = p['id']
            for idx, node in enumerate(p['path_nodes']):
                soc[(pid, idx)] = pl.LpVariable(
                    f"soc_{pid}_{idx}",
                    self.vehicle.min_soc * self.vehicle.battery_capacity_kwh,
                    self.vehicle.battery_capacity_kwh
                )

        t_dest = pl.LpVariable("t_dest", 0, MAX_TRAVEL_TIME_HOURS)
        charging_time = pl.LpVariable("charging_time", 0)
        queue_time = pl.LpVariable("queue_time", 0)
        total_detour_time = pl.LpVariable("total_detour_time", 0)

        prob += pl.lpSum(y[p['id']] for p in self.paths) == 1

        for p in self.paths:
            pid = p['id']
            nodes = p['path_nodes']
            per_edge_energy = p['detailed_energy']['per_edge_energy']
            candidates = p.get('stop_candidates', [])

            cand_by_node = {}
            for c in candidates:
                node_idx = c['node_index']
                cand_by_node.setdefault(node_idx, []).append(c)

            for c in candidates:
                c_key = (pid, c['station']['node_id'])
                u[c_key] = pl.LpVariable(f"u_{pid}_{c['station']['node_id']}", 0, 1, pl.LpBinary)
                delta[c_key] = pl.LpVariable(f"delta_{pid}_{c['station']['node_id']}", 0, self.vehicle.battery_capacity_kwh)
                for tech in TECH_TYPES:
                    z_key = (pid, c['station']['node_id'], tech)
                    z[z_key] = pl.LpVariable(f"z_{pid}_{c['station']['node_id']}_{tech}", 0, 1, pl.LpBinary)
                    w_key = (pid, c['station']['node_id'], tech)
                    w[w_key] = pl.LpVariable(f"w_{pid}_{c['station']['node_id']}_{tech}", 0, self.vehicle.battery_capacity_kwh)

            for node_idx, clist in cand_by_node.items():
                prob += pl.lpSum(u[(pid, c['station']['node_id'])] for c in clist) <= y[pid]

            prob += soc[(pid, 0)] == self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh

            for i in range(len(nodes)-1):
                cand_at_i = cand_by_node.get(i, [])
                detour_sum = pl.lpSum(c['detour_energy'] * u[(pid, c['station']['node_id'])] for c in cand_at_i)
                charge_sum = pl.lpSum(delta[(pid, c['station']['node_id'])] for c in cand_at_i)

                prob += soc[(pid, i+1)] == soc[(pid, i)] - per_edge_energy[i] - detour_sum + charge_sum
                prob += soc[(pid, i+1)] >= self.vehicle.min_soc * self.vehicle.battery_capacity_kwh - M * (1 - y[pid])

            prob += soc[(pid, len(nodes)-1)] >= self.vehicle.arrival_reserve_kwh - M * (1 - y[pid])

            for c in candidates:
                c_key = (pid, c['station']['node_id'])
                prob += delta[c_key] <= self.vehicle.battery_capacity_kwh * u[c_key]

                station = c['station']
                for tech in TECH_TYPES:
                    z_key = (pid, c['station']['node_id'], tech)
                    w_key = (pid, c['station']['node_id'], tech)
                    compat = station['tech_compatibility'].get(tech, 0)
                    prob += z[z_key] <= compat * u[c_key]
                prob += pl.lpSum(z[(pid, c['station']['node_id'], tech)] for tech in TECH_TYPES) == u[c_key]

                for tech in TECH_TYPES:
                    z_key = (pid, c['station']['node_id'], tech)
                    w_key = (pid, c['station']['node_id'], tech)
                    prob += w[w_key] <= self.vehicle.battery_capacity_kwh * z[z_key]
                    prob += w[w_key] <= delta[c_key]
                    prob += w[w_key] >= delta[c_key] - self.vehicle.battery_capacity_kwh * (1 - z[z_key])

                for tech in TECH_TYPES:
                    P = min(station['max_rate_kw'], TECH_COMPATIBILITY[tech][1])
                    eta = TECH_COMPATIBILITY[tech][0]
                    if P * eta > 0:
                        charging_time += w[(pid, c['station']['node_id'], tech)] / (P * eta)
                queue_time += station['queue_time_h'] * u[c_key]
                total_detour_time += c['detour_time'] * u[c_key]

            prob += t_dest >= p['detailed_energy']['total_time_h'] - M * (1 - y[pid])

        total_time = t_dest + total_detour_time + charging_time + queue_time
        prob += total_time <= MAX_TRAVEL_TIME_HOURS
        prob += pl.lpSum(u.values()) <= MAX_STATION_VISITS

        energy_term = pl.lpSum(p['detailed_energy']['total_energy_kwh'] * y[p['id']] for p in self.paths)
        distance_term = pl.lpSum(p['length_m'] / 1000.0 * y[p['id']] for p in self.paths)
        cost_term = pl.lpSum(station['cost_per_kwh'] * delta_key for delta_key in delta.values())

        prob += (weights['energy_weight'] * energy_term +
                 weights['distance_weight'] * distance_term +
                 weights['time_weight'] * total_time +
                 weights['charge_weight'] * cost_term)

        self.problem = prob
        self.variables = {
            'y': y, 'u': u, 'delta': delta, 'z': z, 'w': w,
            'soc': soc, 't_dest': t_dest,
            'charging_time': charging_time, 'queue_time': queue_time, 'total_detour_time': total_detour_time
        }
        self.candidates_info = {p['id']: p.get('stop_candidates', []) for p in self.paths}

        print(f"  Model built with {len(y)} path variables, {len(u)} candidate stop variables")
        return prob

    def solve(self, time_limit=300):
        if not hasattr(self, 'problem'):
            self.build_model("balanced")
        print(f"\nSolving path-selection MILP with detours (real stations only)...")
        start_solve = time.time()
        try:
            solver = pl.PULP_CBC_CMD(msg=True, timeLimit=time_limit, gapRel=0.05, threads=4)
            self.problem.solve(solver)
            status = pl.LpStatus[self.problem.status]
            print(f"Solution status: {status}")
            print(f"Objective value: {pl.value(self.problem.objective):.4f}")
            if status == 'Optimal':
                solution = self._extract_solution()
            else:
                print("No optimal solution, using heuristic (real stations only)...")
                solution = self.get_heuristic_solution()
        except Exception as e:
            print(f"Error solving MILP: {e}")
            import traceback
            traceback.print_exc()
            solution = self.get_heuristic_solution()
        solution['time_s'] = time.time() - start_solve
        return solution

    def _extract_solution(self):
        selected_pid = None
        for pid, var in self.variables['y'].items():
            if var.varValue > 0.5:
                selected_pid = pid
                break
        if selected_pid is None:
            return self.get_heuristic_solution()

        selected_path = self.path_by_id[selected_pid]
        candidates = self.candidates_info[selected_pid]
        detailed = selected_path['detailed_energy']
        charging_stops = []
        total_charge = total_charge_time = total_queue_time = total_detour_time = total_cost = 0.0

        for c in candidates:
            c_key = (selected_pid, c['station']['node_id'])
            u_var = self.variables['u'].get(c_key)
            if u_var and u_var.varValue > 0.5:
                station = c['station']
                charge = self.variables['delta'][c_key].varValue
                tech_used = None
                for tech in TECH_TYPES:
                    z_key = (selected_pid, c['station']['node_id'], tech)
                    z_var = self.variables['z'].get(z_key)
                    if z_var and z_var.varValue > 0.5:
                        tech_used = tech
                        break
                if tech_used is None:
                    tech_used = 'DC' if 'DC' in station['tech_types'] else 'AC'
                P = min(station['max_rate_kw'], TECH_COMPATIBILITY[tech_used][1])
                eta = TECH_COMPATIBILITY[tech_used][0]
                charge_time = charge / (P * eta) if P * eta > 0 else 0
                charging_stops.append({
                    'station': station,
                    'charge_kwh': charge,
                    'charge_time_h': charge_time,
                    'queue_time_h': station['queue_time_h'],
                    'technology': tech_used,
                    'charge_rate_kw': P,
                    'cost_usd': charge * station['cost_per_kwh'],
                    'detour_energy': c['detour_energy'],
                    'detour_time': c['detour_time'],
                    'node_index': c['node_index'],
                    'is_on_path': c['is_on_path']
                })
                total_charge += charge
                total_charge_time += charge_time
                total_queue_time += station['queue_time_h']
                total_detour_time += c['detour_time']
                total_cost += charge * station['cost_per_kwh']

        final_soc = self.variables['soc'][(selected_pid, len(selected_path['path_nodes'])-1)].varValue
        feasible = (final_soc >= self.vehicle.arrival_reserve_kwh - 1e-5)
        return {
            'status': 'Optimal (MILP)',
            'feasible': feasible,
            'selected_path': selected_path,
            'charging_stops': charging_stops,
            'total_energy_kwh': detailed['total_energy_kwh'],
            'total_distance_km': selected_path['length_m'] / 1000,
            'travel_time_h': detailed['total_time_h'],
            'total_detour_time_h': total_detour_time,
            'total_charge_kwh': total_charge,
            'total_charge_time_h': total_charge_time,
            'total_queue_time_h': total_queue_time,
            'total_time_h': detailed['total_time_h'] + total_detour_time + total_charge_time + total_queue_time,
            'total_cost_usd': total_cost,
            'elevation_gain_m': detailed['uphill_elevation_m'],
            'elevation_loss_m': detailed['downhill_elevation_m'],
            'regenerative_energy_kwh': detailed['total_regen_kwh'],
            'arrival_soc': final_soc / self.vehicle.battery_capacity_kwh,
            'remaining_energy_kwh': final_soc
        }

    def get_heuristic_solution(self):
        if not self.paths:
            return {'status': 'Error', 'message': 'No paths available'}

        sorted_paths = sorted(self.paths, key=lambda x: x['detailed_energy']['total_energy_kwh'])

        for path in sorted_paths:
            if self._is_feasible_without_charging(path):
                return self._create_solution_from_path(path)

            sol = self._create_solution_with_charging(path)
            if sol is not None:
                return sol

            sol_detour = self._find_detour_for_path(path)
            if sol_detour is not None:
                return sol_detour

            sol_backtrack = self._backtracking_heuristic(path)
            if sol_backtrack is not None:
                return sol_backtrack

        print("\n      No feasible path found with real charging stations. Returning best guess (may be infeasible).")
        return self._create_solution_from_path(sorted_paths[0])

    def _is_feasible_without_charging(self, path):
        initial = self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh
        min_soc_energy = self.vehicle.min_soc * self.vehicle.battery_capacity_kwh
        cum_energy = path['cum_energy_kwh']
        for e in cum_energy:
            if e > initial - min_soc_energy:
                return False
        return initial - cum_energy[-1] >= self.vehicle.arrival_reserve_kwh

    def _create_solution_from_path(self, path):
        ed = path['detailed_energy']
        initial_energy = self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh
        required = ed['total_energy_kwh'] + self.vehicle.arrival_reserve_kwh
        feasible = (initial_energy >= required)
        return {
            'status': 'Heuristic (no charging)',
            'feasible': feasible,
            'selected_path': path,
            'charging_stops': [],
            'total_energy_kwh': ed['total_energy_kwh'],
            'total_distance_km': path['length_m'] / 1000,
            'travel_time_h': ed['total_time_h'],
            'total_detour_time_h': 0,
            'total_charge_kwh': 0,
            'total_charge_time_h': 0,
            'total_queue_time_h': 0,
            'total_time_h': ed['total_time_h'],
            'total_cost_usd': 0,
            'elevation_gain_m': ed.get('uphill_elevation_m', 0),
            'elevation_loss_m': ed.get('downhill_elevation_m', 0),
            'regenerative_energy_kwh': ed.get('total_regen_kwh', 0),
            'arrival_soc': max(0, (self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh - ed['total_energy_kwh']) / self.vehicle.battery_capacity_kwh),
            'remaining_energy_kwh': max(0, self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh - ed['total_energy_kwh'])
        }

    def _create_solution_with_charging(self, path):
        ed = path['detailed_energy']
        stations = path.get('stations_on_path', [])
        if not stations:
            return None

        # Sort stations: DC first, then AC
        stations.sort(key=lambda s: 0 if 'DC' in s['tech_types'] else 1)

        initial = self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh
        required = ed['total_energy_kwh'] + self.vehicle.arrival_reserve_kwh
        deficit = max(0, required - initial)

        stops = []
        remaining = deficit
        max_charge_per_stop = self.vehicle.battery_capacity_kwh * (1.0 - self.vehicle.min_soc)

        for station in stations[:MAX_STATION_VISITS]:
            if remaining <= 0:
                break
            charge = min(remaining, max_charge_per_stop)
            if charge > 0:
                tech = 'DC' if 'DC' in station['tech_types'] else 'AC'
                rate = min(station['max_rate_kw'], TECH_COMPATIBILITY[tech][1])
                eff = TECH_COMPATIBILITY[tech][0]
                charge_time = max(charge / (rate * eff), MIN_CHARGING_TIME)
                stops.append({
                    'station': station,
                    'charge_kwh': charge,
                    'charge_time_h': charge_time,
                    'queue_time_h': station['queue_time_h'],
                    'technology': tech,
                    'charge_rate_kw': rate,
                    'cost_usd': charge * station['cost_per_kwh']
                })
                remaining -= charge

        if remaining > 1e-3:
            return None

        total_charge = sum(s['charge_kwh'] for s in stops)
        total_charge_time = sum(s['charge_time_h'] for s in stops)
        total_queue_time = sum(s['queue_time_h'] for s in stops)
        total_cost = sum(s['cost_usd'] for s in stops)

        final_energy = initial + total_charge - ed['total_energy_kwh']
        feasible = (final_energy >= self.vehicle.arrival_reserve_kwh - 1e-5)
        return {
            'status': 'Heuristic with charging (on-path)',
            'feasible': feasible,
            'selected_path': path,
            'charging_stops': stops,
            'total_energy_kwh': ed['total_energy_kwh'],
            'total_distance_km': path['length_m'] / 1000,
            'travel_time_h': ed['total_time_h'],
            'total_detour_time_h': 0,
            'total_charge_kwh': total_charge,
            'total_charge_time_h': total_charge_time,
            'total_queue_time_h': total_queue_time,
            'total_time_h': ed['total_time_h'] + total_charge_time + total_queue_time,
            'total_cost_usd': total_cost,
            'elevation_gain_m': ed.get('uphill_elevation_m', 0),
            'elevation_loss_m': ed.get('downhill_elevation_m', 0),
            'regenerative_energy_kwh': ed.get('total_regen_kwh', 0),
            'arrival_soc': final_energy / self.vehicle.battery_capacity_kwh,
            'remaining_energy_kwh': final_energy
        }

    def _find_detour_for_path(self, path):
        nodes = path['path_nodes']
        cum_energy = path['cum_energy_kwh']
        initial = self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh
        min_soc_energy = self.vehicle.min_soc * self.vehicle.battery_capacity_kwh

        deficit_index = None
        for i, e in enumerate(cum_energy):
            if e > initial - min_soc_energy:
                deficit_index = i
                break
        if deficit_index is None:
            return None

        critical_node = nodes[deficit_index]
        node_data = self.graph.nodes[critical_node]
        lat, lon = node_data['y'], node_data['x']
        # Get all stations within radius and choose best (prefer DC)
        stations_in_radius = self.station_manager.find_stations_within_radius(lat, lon, MAX_DETOUR_KM)
        if not stations_in_radius:
            return None
        # Score stations: distance * (0.9 if DC else 1.0)
        best_station = None
        best_score = float('inf')
        for station in stations_in_radius:
            dist = geodesic((lat, lon), (station['latitude'], station['longitude'])).km
            score = dist * (0.9 if 'DC' in station['tech_types'] else 1.0)
            if score < best_score:
                best_score = score
                best_station = station
        if best_station is None:
            return None
        station = best_station

        station_node = station['node_id']
        try:
            path_to = nx.shortest_path(self.graph, critical_node, station_node, weight='length')
            path_back = nx.shortest_path(self.graph, station_node, critical_node, weight='length')
        except nx.NetworkXNoPath:
            return None

        weather_data = self.weather_data
        energy_calc = EnergyCalculator(self.vehicle, None)
        detour_energy = 0.0
        detour_time = 0.0
        detour_distance = 0.0
        for i in range(len(path_to)-1):
            u, v = path_to[i], path_to[i+1]
            edge = energy_calc.calculate_edge_energy_simplified(u, v, self.graph, weather_data)
            detour_energy += edge['energy_kwh']
            detour_time += edge['travel_time_s']
            detour_distance += edge['distance_m']
        for i in range(len(path_back)-1):
            u, v = path_back[i], path_back[i+1]
            edge = energy_calc.calculate_edge_energy_simplified(u, v, self.graph, weather_data)
            detour_energy += edge['energy_kwh']
            detour_time += edge['travel_time_s']
            detour_distance += edge['distance_m']

        soc_before = initial - cum_energy[deficit_index]
        remaining_need = (cum_energy[-1] - cum_energy[deficit_index]) + detour_energy + self.vehicle.arrival_reserve_kwh
        charge_needed = max(0, remaining_need - soc_before)
        if charge_needed <= 0:
            return None

        max_charge = self.vehicle.battery_capacity_kwh - soc_before
        charge_kwh = min(charge_needed, max_charge)
        if charge_kwh <= 0:
            return None

        tech = 'DC' if 'DC' in station['tech_types'] else 'AC'
        rate = min(station['max_rate_kw'], TECH_COMPATIBILITY[tech][1])
        eff = TECH_COMPATIBILITY[tech][0]
        charge_time = max(charge_kwh / (rate * eff), MIN_CHARGING_TIME)

        final_soc = soc_before + charge_kwh - remaining_need
        feasible = (final_soc >= self.vehicle.arrival_reserve_kwh - 1e-5)
        if not feasible:
            return None

        stop = {
            'station': station,
            'charge_kwh': charge_kwh,
            'charge_time_h': charge_time,
            'queue_time_h': station['queue_time_h'],
            'technology': tech,
            'charge_rate_kw': rate,
            'cost_usd': charge_kwh * station['cost_per_kwh']
        }

        total_energy = path['detailed_energy']['total_energy_kwh'] + detour_energy
        total_distance = path['length_m']/1000 + detour_distance/1000
        travel_time = path['detailed_energy']['total_time_h'] + detour_time/3600
        total_time = travel_time + charge_time + station['queue_time_h']
        total_charge = charge_kwh
        total_charge_time = charge_time
        total_queue = station['queue_time_h']
        total_cost = stop['cost_usd']

        return {
            'status': 'Heuristic with detour',
            'feasible': feasible,
            'selected_path': path,
            'charging_stops': [stop],
            'total_energy_kwh': total_energy,
            'total_distance_km': total_distance,
            'travel_time_h': travel_time,
            'total_detour_time_h': detour_time/3600,
            'total_charge_kwh': total_charge,
            'total_charge_time_h': total_charge_time,
            'total_queue_time_h': total_queue,
            'total_time_h': total_time,
            'total_cost_usd': total_cost,
            'elevation_gain_m': path['detailed_energy'].get('uphill_elevation_m', 0),
            'elevation_loss_m': path['detailed_energy'].get('downhill_elevation_m', 0),
            'regenerative_energy_kwh': path['detailed_energy'].get('total_regen_kwh', 0),
            'arrival_soc': final_soc / self.vehicle.battery_capacity_kwh,
            'remaining_energy_kwh': final_soc
        }

    def _backtracking_heuristic(self, path):
        nodes = path['path_nodes']
        per_edge_energy = path['detailed_energy']['per_edge_energy']
        per_edge_time = path['detailed_energy']['per_edge_time']
        cum_energy = path['cum_energy_kwh']

        i = 0
        current_soc = self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh
        stops = []
        soc_history = [current_soc]
        used_stations = set()

        max_soc = self.vehicle.battery_capacity_kwh
        min_soc = self.vehicle.min_soc * max_soc
        reserve = self.vehicle.arrival_reserve_kwh

        while i < len(nodes) - 1:
            if current_soc - per_edge_energy[i] >= min_soc:
                current_soc -= per_edge_energy[i]
                soc_history.append(current_soc)
                i += 1
            else:
                result = self._extended_advanced_station_insertion(path, i, current_soc, max_soc)
                if result is None:
                    break

                station_node, insert_index, detour_energy, detour_time, detour_distance = result
                station = self.station_by_node[station_node]
                if station_node in used_stations:
                    break

                current_soc = soc_history[insert_index]
                soc_history = soc_history[:insert_index+1]
                stops = [s for s in stops if s[0] <= insert_index]

                charge_needed = max(0, max_soc - current_soc)
                tech = 'DC' if 'DC' in station['tech_types'] else 'AC'
                rate = min(station['max_rate_kw'], TECH_COMPATIBILITY[tech][1])
                eff = TECH_COMPATIBILITY[tech][0]
                charge_time = charge_needed / (rate * eff) if rate * eff > 0 else 0
                if charge_time < MIN_CHARGING_TIME:
                    charge_time = MIN_CHARGING_TIME

                current_soc += charge_needed
                current_soc -= detour_energy
                if current_soc < min_soc:
                    break

                stops.append((insert_index, station_node, charge_needed, tech, detour_energy, detour_time, detour_distance))
                used_stations.add(station_node)
                soc_history.append(current_soc)
                i = insert_index

                if len(stops) > MAX_STATION_VISITS:
                    break

        if i == len(nodes) - 1 and current_soc >= reserve:
            stop_list = []
            total_charge = 0.0
            total_charge_time = 0.0
            total_queue_time = 0.0
            total_detour_time = 0.0
            total_detour_distance = 0.0
            total_cost = 0.0

            for (node_idx, station_node, charge_kwh, tech, detour_energy, detour_time, detour_distance) in stops:
                station = self.station_by_node[station_node]
                rate = min(station['max_rate_kw'], TECH_COMPATIBILITY[tech][1])
                eff = TECH_COMPATIBILITY[tech][0]
                charge_time = charge_kwh / (rate * eff) if rate * eff > 0 else 0
                if charge_time < MIN_CHARGING_TIME:
                    charge_time = MIN_CHARGING_TIME
                stop_list.append({
                    'station': station,
                    'charge_kwh': charge_kwh,
                    'charge_time_h': charge_time,
                    'queue_time_h': station['queue_time_h'],
                    'technology': tech,
                    'charge_rate_kw': rate,
                    'cost_usd': charge_kwh * station['cost_per_kwh'],
                    'detour_energy': detour_energy,
                    'detour_time': detour_time,
                    'detour_distance': detour_distance,
                    'node_index': node_idx,
                    'is_on_path': (detour_energy == 0)
                })
                total_charge += charge_kwh
                total_charge_time += charge_time
                total_queue_time += station['queue_time_h']
                total_detour_time += detour_time
                total_detour_distance += detour_distance
                total_cost += charge_kwh * station['cost_per_kwh']

            travel_time = path['detailed_energy']['total_time_h'] + total_detour_time
            total_time = travel_time + total_charge_time + total_queue_time
            final_soc = current_soc
            feasible = (final_soc >= reserve - 1e-5)

            return {
                'status': 'Heuristic (backtracking with Extended Advanced Insertion)',
                'feasible': feasible,
                'selected_path': path,
                'charging_stops': stop_list,
                'total_energy_kwh': path['detailed_energy']['total_energy_kwh'] + sum(s['detour_energy'] for s in stop_list),
                'total_distance_km': path['length_m'] / 1000 + total_detour_distance,
                'travel_time_h': travel_time,
                'total_detour_time_h': total_detour_time,
                'total_charge_kwh': total_charge,
                'total_charge_time_h': total_charge_time,
                'total_queue_time_h': total_queue_time,
                'total_time_h': total_time,
                'total_cost_usd': total_cost,
                'elevation_gain_m': path['detailed_energy'].get('uphill_elevation_m', 0),
                'elevation_loss_m': path['detailed_energy'].get('downhill_elevation_m', 0),
                'regenerative_energy_kwh': path['detailed_energy'].get('total_regen_kwh', 0),
                'arrival_soc': final_soc / self.vehicle.battery_capacity_kwh,
                'remaining_energy_kwh': final_soc
            }

        return None

# ============================
# TRUE ALNS OPTIMIZER (DC-preferring)
# ============================
class TrueALNSOptimizer:
    def __init__(self, all_paths, G, vehicle_config, energy_calc, weather,
                 max_iter=500, temp_initial=100.0, cooling_rate=0.995,
                 max_detour_km=MAX_DETOUR_KM):
        self.all_paths = all_paths
        self.G = G
        self.vehicle = vehicle_config
        self.energy_calc = energy_calc
        self.weather = weather
        self.max_iter = max_iter
        self.temp = temp_initial
        self.cooling_rate = cooling_rate
        self.max_detour_km = max_detour_km

        self._precompute_detour_paths()

        self.destroy_operators = [
            ("random_removal", self.destroy_random, 1),
            ("worst_removal", self.destroy_worst, 1),
            ("cluster_removal", self.destroy_cluster, 2)
        ]
        self.repair_operators = [
            ("feasibility", self.repair_feasibility),
            ("feasibility2", self.repair_feasibility),
            ("feasibility3", self.repair_feasibility)
        ]
        self.path_operators = [
            ("random_path", self.change_path_random),
            ("best_energy_path", self.change_path_best_energy),
            ("similar_path", self.change_path_similar)
        ]

        self.n_pairs = len(self.destroy_operators) * len(self.repair_operators)
        self.weights = [1.0] * self.n_pairs
        self.scores = [0.0] * self.n_pairs
        self.decay = 0.95

    def _precompute_detour_paths(self):
        for path in self.all_paths:
            for cand in path.get('stop_candidates', []):
                if 'full_detour_nodes' in cand:
                    continue
                station_node = cand['station']['node_id']
                ins = cand['node_index']
                if ins <= 0 or ins >= len(path['path_nodes']):
                    cand['full_detour_nodes'] = []
                    cand['insert_before'] = -1
                    continue
                start_node = path['path_nodes'][ins-1]
                end_node = path['path_nodes'][ins]
                try:
                    path1 = nx.shortest_path(self.G, start_node, station_node, weight='length')
                    path2 = nx.shortest_path(self.G, station_node, end_node, weight='length')
                    full = path1 + path2[1:]
                    cand['full_detour_nodes'] = full
                    cand['insert_before'] = ins
                except nx.NetworkXNoPath:
                    cand['full_detour_nodes'] = []
                    cand['insert_before'] = -1

    def evaluate_solution(self, path_id, selected_indices):
        path = self.all_paths[path_id]
        base_nodes = path['path_nodes']
        candidates = path['stop_candidates']
        selected_cands = [candidates[i] for i in selected_indices]
        selected_cands.sort(key=lambda x: x['insert_before'], reverse=True)

        nodes = list(base_nodes)
        for cand in selected_cands:
            ins = cand['insert_before']
            if ins <= 0 or ins >= len(nodes):
                continue
            detour = cand.get('full_detour_nodes', [])
            if len(detour) < 2:
                continue
            nodes = nodes[:ins-1] + detour + nodes[ins:]

        detailed = self.energy_calc.calculate_path_energy_detailed(nodes, self.G, self.weather)
        total_energy = detailed['total_energy_kwh']
        total_travel_time = detailed['total_time_h']
        total_distance = sum(detailed['per_edge_distance']) / 1000.0

        cum_energy_from = [0.0] * (len(nodes) + 1)
        for i in range(len(nodes)-1, -1, -1):
            if i < len(nodes)-1:
                cum_energy_from[i] = cum_energy_from[i+1] + detailed['per_edge_energy'][i]

        current_soc = self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh
        min_soc_energy = self.vehicle.min_soc * self.vehicle.battery_capacity_kwh
        feasible = True
        charging_stops = []
        total_charge_cost = 0.0
        total_charge_time = 0.0
        total_queue_time = 0.0
        first_violation_idx = None
        selected_station_nodes = {cand['station']['node_id'] for cand in selected_cands}
        battery_capacity = self.vehicle.battery_capacity_kwh
        min_charge = MIN_CHARGE_TO_VISIT

        for i, edge_energy in enumerate(detailed['per_edge_energy']):
            u = nodes[i]
            if u in selected_station_nodes:
                station_cand = next((c for c in selected_cands if c['station']['node_id'] == u), None)
                if station_cand:
                    station = station_cand['station']
                    charge_kwh = station_cand.get('charge_kwh', 0)
                    if charge_kwh <= 0:
                        energy_to_dest = cum_energy_from[i]
                        needed = energy_to_dest + self.vehicle.arrival_reserve_kwh - current_soc
                        needed = max(0, needed)
                        max_charge = battery_capacity - current_soc
                        if needed > 0:
                            needed = max(needed, min_charge)
                        charge_kwh = min(needed, max_charge)
                    charge_kwh = min(charge_kwh, battery_capacity - current_soc)

                    if charge_kwh > 0:
                        tech = 'DC' if 'DC' in station['tech_types'] else 'AC'
                        rate = min(station['max_rate_kw'], TECH_COMPATIBILITY[tech][1])
                        eff = TECH_COMPATIBILITY[tech][0]
                        charge_time = charge_kwh / (rate * eff) if rate > 0 else 0
                        total_charge_time += charge_time
                        total_charge_cost += charge_kwh * station['cost_per_kwh']
                        total_queue_time += station['queue_time_h']
                        current_soc = min(battery_capacity, current_soc + charge_kwh)
                        charging_stops.append({
                            'station': station,
                            'charge_kwh': charge_kwh,
                            'charge_time_h': charge_time,
                            'queue_time_h': station['queue_time_h'],
                            'technology': tech,
                            'cost_usd': charge_kwh * station['cost_per_kwh'],
                            'detour_energy': station_cand['detour_energy'],
                            'detour_time': station_cand['detour_time']
                        })
            new_soc = current_soc - edge_energy
            if new_soc < min_soc_energy - 1e-6 and first_violation_idx is None:
                first_violation_idx = i
                feasible = False
            if new_soc < -1e-6:
                feasible = False
            current_soc = new_soc

        if current_soc < self.vehicle.arrival_reserve_kwh - 1e-6:
            feasible = False
            if first_violation_idx is None:
                first_violation_idx = len(detailed['per_edge_energy']) - 1

        total_time = total_travel_time + total_charge_time + total_queue_time
        w = OPTIMIZATION_WEIGHTS["balanced"]
        total_cost = (w['energy_weight'] * total_energy +
                      w['time_weight'] * total_time +
                      w['charge_weight'] * total_charge_cost)

        return {
            'nodes': nodes,
            'total_cost': total_cost,
            'total_energy_kwh': total_energy,
            'travel_time_h': total_travel_time,
            'total_time_h': total_time,
            'total_distance_km': total_distance,
            'total_charge_kwh': sum(s['charge_kwh'] for s in charging_stops),
            'total_charge_time_h': total_charge_time,
            'total_queue_time_h': total_queue_time,
            'total_cost_usd': total_charge_cost,
            'charging_stops': charging_stops,
            'feasible': feasible,
            'first_violation_idx': first_violation_idx,
            'path_id': path_id,
            'selected_indices': set(selected_indices),
            'regenerative_energy_kwh': detailed['total_regen_kwh'],
            'elevation_gain_m': detailed['uphill_elevation_m'],
            'elevation_loss_m': detailed['downhill_elevation_m']
        }

    def destroy_random(self, path_id, selected_indices, k=1):
        if not selected_indices:
            return selected_indices
        to_remove = set(random.sample(list(selected_indices), min(k, len(selected_indices))))
        return selected_indices - to_remove

    def destroy_worst(self, path_id, selected_indices, k=1):
        if not selected_indices:
            return selected_indices
        path = self.all_paths[path_id]
        cands = [(i, path['stop_candidates'][i]) for i in selected_indices]
        cands.sort(key=lambda x: x[1].get('detour_energy', 0), reverse=True)
        to_remove = {cands[j][0] for j in range(min(k, len(cands)))}
        return selected_indices - to_remove

    def destroy_cluster(self, path_id, selected_indices, k=2):
        if len(selected_indices) <= 1:
            return selected_indices
        path = self.all_paths[path_id]
        cand_list = [(i, path['stop_candidates'][i]['insert_before']) for i in selected_indices]
        cand_list.sort(key=lambda x: x[1])
        start = random.randint(0, len(cand_list)-1)
        to_remove = set()
        for j in range(k):
            idx = (start + j) % len(cand_list)
            to_remove.add(cand_list[idx][0])
        return selected_indices - to_remove

    def repair_feasibility(self, path_id, selected_indices, max_add=5):
        path = self.all_paths[path_id]
        all_candidates = list(range(len(path['stop_candidates'])))
        current_selected = set(selected_indices)

        current_eval = self.evaluate_solution(path_id, current_selected)

        if current_eval['feasible']:
            return self._improve_feasible(path_id, current_selected)

        added = 0
        while added < max_add and not current_eval['feasible']:
            viol_idx = current_eval.get('first_violation_idx')
            if viol_idx is None:
                viol_idx = len(current_eval['nodes']) - 2

            candidates = []
            for idx in all_candidates:
                if idx in current_selected:
                    continue
                cand = path['stop_candidates'][idx]
                if cand['insert_before'] <= viol_idx + 1:
                    candidates.append((idx, cand))

            if not candidates:
                break

            best_idx = None
            best_eval = None
            best_cost = float('inf')

            for idx, cand in candidates:
                cum_before = path['cum_energy_kwh'][cand['insert_before']]
                soc_at_station = self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh - cum_before
                soc_at_station -= cand.get('detour_energy', 0)

                remaining_base = path['detailed_energy']['total_energy_kwh'] - cum_before
                total_needed_from_station = remaining_base + cand.get('detour_energy', 0) + self.vehicle.arrival_reserve_kwh
                needed_charge = max(0, total_needed_from_station - soc_at_station)

                min_charge = MIN_CHARGE_TO_VISIT
                if needed_charge < min_charge and needed_charge > 0:
                    needed_charge = min_charge

                max_charge = self.vehicle.battery_capacity_kwh - soc_at_station
                needed_charge = min(needed_charge, max_charge)

                if needed_charge <= 0:
                    continue

                cand['charge_kwh'] = needed_charge
                new_selected = current_selected | {idx}
                new_eval = self.evaluate_solution(path_id, new_selected)

                # Apply DC preference: multiply total cost by 0.95 if the station is DC
                station = cand['station']
                pref = 0.95 if 'DC' in station['tech_types'] else 1.0
                adjusted_cost = new_eval['total_cost'] * pref

                if new_eval['feasible'] and adjusted_cost < best_cost:
                    best_cost = adjusted_cost
                    best_idx = idx
                    best_eval = new_eval
                elif not new_eval['feasible'] and best_eval is None:
                    if adjusted_cost < best_cost:
                        best_cost = adjusted_cost
                        best_idx = idx
                        best_eval = new_eval

            if best_idx is not None:
                current_selected.add(best_idx)
                current_eval = best_eval
                added += 1
            else:
                break

        return current_selected

    def _improve_feasible(self, path_id, selected_indices):
        current_selected = set(selected_indices)
        current_eval = self.evaluate_solution(path_id, current_selected)
        if not current_eval['feasible']:
            return current_selected

        improved = True
        while improved:
            improved = False
            for idx in list(current_selected):
                new_selected = current_selected - {idx}
                new_eval = self.evaluate_solution(path_id, new_selected)
                if new_eval['feasible'] and new_eval['total_cost'] < current_eval['total_cost']:
                    current_selected = new_selected
                    current_eval = new_eval
                    improved = True
                    break
        return current_selected

    def change_path_random(self, current_path_id, selected_indices):
        new_id = random.randint(0, len(self.all_paths)-1)
        return new_id, set()

    def change_path_best_energy(self, current_path_id, selected_indices):
        best_id = min(range(len(self.all_paths)), key=lambda i: self.all_paths[i]['detailed_energy']['total_energy_kwh'])
        return best_id, set()

    def change_path_similar(self, current_path_id, selected_indices):
        current_energy = self.all_paths[current_path_id]['detailed_energy']['total_energy_kwh']
        candidates = [(i, abs(self.all_paths[i]['detailed_energy']['total_energy_kwh'] - current_energy))
                      for i in range(len(self.all_paths)) if i != current_path_id]
        if not candidates:
            return current_path_id, selected_indices
        candidates.sort(key=lambda x: x[1])
        new_id = candidates[0][0]
        return new_id, set()

    def run(self, initial_path_id=None, initial_selected=None):
        start_time = time.time()
        if initial_path_id is None:
            initial_path_id = min(range(len(self.all_paths)), key=lambda i: self.all_paths[i]['detailed_energy']['total_energy_kwh'])
        if initial_selected is None:
            initial_selected = set()

        current_eval = self.evaluate_solution(initial_path_id, initial_selected)
        if not current_eval['feasible']:
            print("  ALNS: Initial solution infeasible, running forced repair...")
            repaired_selected = self.repair_feasibility(initial_path_id, set())
            current_eval = self.evaluate_solution(initial_path_id, repaired_selected)

        best_sol = (current_eval['path_id'], current_eval['selected_indices'], current_eval['total_cost'])
        if not current_eval['feasible']:
            best_sol = (current_eval['path_id'], current_eval['selected_indices'], float('inf'))

        temp = self.temp
        for it in range(self.max_iter):
            if random.random() < 0.3:
                _, op_func = random.choice(self.path_operators)
                new_path_id, new_selected = op_func(current_eval['path_id'], current_eval['selected_indices'])
                new_eval = self.evaluate_solution(new_path_id, new_selected)
                if new_eval['feasible'] and new_eval['total_cost'] < best_sol[2]:
                    best_sol = (new_eval['path_id'], new_eval['selected_indices'], new_eval['total_cost'])
                if new_eval['feasible'] and (new_eval['total_cost'] < current_eval['total_cost'] or
                    random.random() < math.exp((current_eval['total_cost'] - new_eval['total_cost']) / temp)):
                    current_eval = new_eval
            else:
                idx = random.choices(range(self.n_pairs), weights=self.weights)[0]
                d_name, d_func, d_k = self.destroy_operators[idx // len(self.repair_operators)]
                r_name, r_func = self.repair_operators[idx % len(self.repair_operators)]
                after_destroy = d_func(current_eval['path_id'], current_eval['selected_indices'], d_k)
                after_repair = r_func(current_eval['path_id'], after_destroy)
                new_eval = self.evaluate_solution(current_eval['path_id'], after_repair)

                if new_eval['feasible'] and (new_eval['total_cost'] < current_eval['total_cost'] or
                    random.random() < math.exp((current_eval['total_cost'] - new_eval['total_cost']) / temp)):
                    current_eval = new_eval
                    if new_eval['total_cost'] < best_sol[2]:
                        best_sol = (new_eval['path_id'], new_eval['selected_indices'], new_eval['total_cost'])
                        self.scores[idx] += 10
                    else:
                        self.scores[idx] += 5
                else:
                    self.scores[idx] += 1

            if it % 50 == 0:
                total_score = sum(self.scores)
                if total_score > 0:
                    for i in range(self.n_pairs):
                        self.weights[i] = self.weights[i] * self.decay + (self.scores[i]/total_score) * (1 - self.decay)
                self.scores = [0.0] * self.n_pairs
            temp *= self.cooling_rate

        best_path_id, best_selected, best_cost_val = best_sol
        final_eval = self.evaluate_solution(best_path_id, best_selected)
        if not final_eval['feasible']:
            final_selected = self.repair_feasibility(best_path_id, best_selected, max_add=3)
            final_eval = self.evaluate_solution(best_path_id, final_selected)
        final_eval['method'] = 'True ALNS (strict feasibility + min 2kWh charge)'
        final_eval['time_s'] = time.time() - start_time
        return final_eval

# ============================
# MMACO OPTIMIZER (DC-preferring via heuristics)
# ============================
class MMACOOptimizer:
    def __init__(self, all_paths, G, vehicle_config, energy_calc, weather,
                 n_ants=10, max_iter=100, rho=0.1, alpha=1.0, beta=2.0,
                 tau_min=0.01, tau_max=10.0, max_stations=3,
                 max_detour_km=MAX_DETOUR_KM):
        self.all_paths    = all_paths
        self.G            = G
        self.vehicle      = vehicle_config
        self.energy_calc  = energy_calc
        self.weather      = weather
        self.n_ants       = n_ants
        self.max_iter     = max_iter
        self.rho          = rho
        self.alpha        = alpha
        self.beta         = beta
        self.tau_min      = tau_min
        self.tau_max      = tau_max
        self.max_stations = max_stations
        self.max_detour_km = max_detour_km

        # Path heuristic: lower energy   higher desirability
        self.path_heuristic = [
            1.0 / (p['detailed_energy']['total_energy_kwh'] + 1e-6)
            for p in self.all_paths
        ]

        # Station heuristic: DC stations get a 30% boost (smaller effective base)
        self.candidate_heuristics = []
        for path in self.all_paths:
            path_heur = []
            for c in path.get('stop_candidates', []):
                base = c.get('detour_energy', 0) + 1e-6
                if 'DC' in c['station']['tech_types']:
                    base *= 0.7
                path_heur.append(1.0 / base)
            self.candidate_heuristics.append(path_heur)

        self.path_tau    = [1.0] * len(self.all_paths)
        self.station_tau = [
            [1.0] * len(path.get('stop_candidates', []))
            for path in self.all_paths
        ]

        self.best_solution = None
        self.best_cost     = float('inf')

    # ------------------------------------------------------------------
    # Helper: first edge index where cumulative energy would violate
    # min_soc if no charging occurs on this path.
    # ------------------------------------------------------------------
    def _find_violation_index(self, path_id):
        path      = self.all_paths[path_id]
        cum_energy = path['cum_energy_kwh']
        initial   = self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh
        min_soc_e = self.vehicle.min_soc    * self.vehicle.battery_capacity_kwh
        for idx, e in enumerate(cum_energy):
            if initial - e < min_soc_e:
                return idx
        return None

    # ------------------------------------------------------------------
    # Core evaluation: build expanded node list, simulate SoC, compute cost
    # ------------------------------------------------------------------
    def _evaluate_solution(self, path_id, selected_indices):
        path       = self.all_paths[path_id]
        base_nodes = path['path_nodes']
        candidates = path['stop_candidates']
        selected_cands = [candidates[i] for i in selected_indices]

        # Insert detour nodes in reverse-index order so earlier indices stay valid
        selected_cands_sorted = sorted(
            selected_cands, key=lambda x: x['insert_before'], reverse=True
        )
        nodes = list(base_nodes)
        for cand in selected_cands_sorted:
            ins    = cand['insert_before']
            detour = cand.get('full_detour_nodes', [])
            if ins <= 0 or ins >= len(nodes) or len(detour) < 2:
                continue
            nodes = nodes[:ins - 1] + detour + nodes[ins:]

        detailed = self.energy_calc.calculate_path_energy_detailed(
            nodes, self.G, self.weather
        )
        per_edge_energy   = detailed['per_edge_energy']
        total_energy      = detailed['total_energy_kwh']
        total_travel_time = detailed['total_time_h']
        total_distance    = sum(detailed['per_edge_distance']) / 1000.0

        # Map station nodes   candidate structs (first occurrence in expanded list)
        station_node_to_cand = {cand['station']['node_id']: cand
                                for cand in selected_cands}
        pos_to_cand = {}
        for idx, node in enumerate(nodes):
            if node in station_node_to_cand and idx not in pos_to_cand:
                pos_to_cand[idx] = station_node_to_cand[node]

        current_soc      = self.vehicle.initial_soc * self.vehicle.battery_capacity_kwh
        battery_capacity = self.vehicle.battery_capacity_kwh
        min_soc_energy   = self.vehicle.min_soc * battery_capacity
        arrival_reserve  = self.vehicle.arrival_reserve_kwh

        feasible            = True
        first_violation_idx = None
        charging_stops      = []
        total_charge_cost   = 0.0
        total_charge_time_h = 0.0
        total_queue_time_h  = 0.0

        for i, edge_energy in enumerate(per_edge_energy):

            #    Charging event at position i                               
            if i in pos_to_cand:
                cand    = pos_to_cand[i]
                station = cand['station']

                future_edges = per_edge_energy[i:]

                # Requirement 1: SoC must never drop below min_soc on any
                #                future edge after charging here.
                running_soc    = current_soc
                min_future_soc = current_soc
                for fe in future_edges:
                    running_soc   -= fe
                    min_future_soc = min(min_future_soc, running_soc)
                soc_floor_deficit = min_soc_energy - min_future_soc   # negative   no shortfall

                # Requirement 2: enough energy to reach destination with reserve
                arrival_deficit = (sum(future_edges) + arrival_reserve) - current_soc

                # Charge the maximum of both requirements
                needed     = max(0.0, soc_floor_deficit, arrival_deficit)
                max_charge = battery_capacity - current_soc

                if needed <= 0:
                    # No charge actually required -- skip this stop entirely
                    # to avoid wasteful ghost stops that inflate cost/time
                    charge_kwh = 0.0
                elif max_charge >= MIN_CHARGE_TO_VISIT:
                    # Charge at least MIN_CHARGE_TO_VISIT when we do stop
                    charge_kwh = min(max(needed, MIN_CHARGE_TO_VISIT), max_charge)
                else:
                    charge_kwh = min(needed, max_charge)

                if charge_kwh > 0:
                    tech        = 'DC' if 'DC' in station['tech_types'] else 'AC'
                    rate        = min(station['max_rate_kw'], TECH_COMPATIBILITY[tech][1])
                    eff         = TECH_COMPATIBILITY[tech][0]
                    charge_time = charge_kwh / (rate * eff) if rate > 0 else 0.0

                    current_soc          = min(battery_capacity, current_soc + charge_kwh)
                    total_charge_time_h += charge_time
                    total_charge_cost   += charge_kwh * station['cost_per_kwh']
                    total_queue_time_h  += station['queue_time_h']

                    charging_stops.append({
                        'station':       station,
                        'charge_kwh':    charge_kwh,
                        'charge_time_h': charge_time,
                        'queue_time_h':  station['queue_time_h'],
                        'technology':    tech,
                        'cost_usd':      charge_kwh * station['cost_per_kwh'],
                        'detour_energy': cand['detour_energy'],
                        'detour_time':   cand['detour_time']
                    })

            #    Traverse edge i                                            
            new_soc = current_soc - edge_energy
            if new_soc < min_soc_energy - 1e-6 and first_violation_idx is None:
                first_violation_idx = i
                feasible = False
            if new_soc < -1e-6:
                feasible = False
            current_soc = new_soc

        # Final arrival-reserve check
        if current_soc < arrival_reserve - 1e-6:
            feasible = False
            if first_violation_idx is None:
                first_violation_idx = len(per_edge_energy) - 1

        total_time_h = total_travel_time + total_charge_time_h + total_queue_time_h
        w            = OPTIMIZATION_WEIGHTS["balanced"]
        # charge_weight is already scaled for INR (0.1/83.0) in OPTIMIZATION_WEIGHTS
        total_cost   = (w['energy_weight']  * total_energy      +
                        w['time_weight']    * total_time_h      +
                        w['charge_weight']  * total_charge_cost)

        return {
            'nodes':                   nodes,
            'total_cost':              total_cost,
            'total_energy_kwh':        total_energy,
            'travel_time_h':           total_travel_time,
            'total_time_h':            total_time_h,
            'total_distance_km':       total_distance,
            'total_charge_kwh':        sum(s['charge_kwh'] for s in charging_stops),
            'total_charge_time_h':     total_charge_time_h,
            'total_queue_time_h':      total_queue_time_h,
            'total_cost_usd':          total_charge_cost,
            'charging_stops':          charging_stops,
            'feasible':                feasible,
            'first_violation_idx':     first_violation_idx,
            'path_id':                 path_id,
            'selected_indices':        set(selected_indices),
            'regenerative_energy_kwh': detailed['total_regen_kwh'],
            'elevation_gain_m':        detailed['uphill_elevation_m'],
            'elevation_loss_m':        detailed['downhill_elevation_m']
        }

    # ------------------------------------------------------------------
    # Path selection via pheromone   heuristic roulette wheel
    # ------------------------------------------------------------------
    def _select_path(self):
        probs = [
            (self.path_tau[i] ** self.alpha) * (self.path_heuristic[i] ** self.beta)
            for i in range(len(self.all_paths))
        ]
        total = sum(probs)
        if total == 0:
            return random.randint(0, len(self.all_paths) - 1)
        probs = [p / total for p in probs]
        return random.choices(range(len(self.all_paths)), weights=probs)[0]

    # ------------------------------------------------------------------
    # Station selection with rolling violation-aware guidance
    # ------------------------------------------------------------------
    def _select_stations(self, path_id, max_stations):
        path       = self.all_paths[path_id]
        candidates = path.get('stop_candidates', [])
        if not candidates:
            return set()

        # Start from the unforced violation point on this path
        violation_idx = self._find_violation_index(path_id)

        n_cand    = len(candidates)
        tau_list  = self.station_tau[path_id]
        heur_list = self.candidate_heuristics[path_id]
        selected  = set()

        for _ in range(max_stations):
            remaining = [i for i in range(n_cand) if i not in selected]
            if not remaining:
                break

            # Prefer stations that sit before the current violation point
            if violation_idx is not None:
                pre_violation = [i for i in remaining
                                 if candidates[i]['insert_before'] <= violation_idx]
                if pre_violation:
                    remaining = pre_violation
                # else: fall through and let the ant pick freely

            probs = [
                (tau_list[i] ** self.alpha) * (heur_list[i] ** self.beta)
                for i in remaining
            ]
            total = sum(probs)
            if total == 0:
                break
            probs  = [p / total for p in probs]
            chosen = random.choices(remaining, weights=probs)[0]
            selected.add(chosen)

            # Simulate a full recharge at the chosen station and re-scan
            # remaining edges to update violation_idx for the next pick.
            chosen_cand   = candidates[chosen]
            insert_before = chosen_cand['insert_before']
            cum_energy    = path['cum_energy_kwh']
            battery_cap   = self.vehicle.battery_capacity_kwh
            min_soc_e     = self.vehicle.min_soc * battery_cap

            soc_at_station = (self.vehicle.initial_soc * battery_cap
                              - (cum_energy[insert_before]
                                 if insert_before < len(cum_energy) else 0))
            # Assume best-case: full recharge to battery_cap
            soc_after_charge = battery_cap

            violation_idx = None
            running_soc   = soc_after_charge
            per_edge      = path['detailed_energy']['per_edge_energy']
            for idx in range(insert_before, len(per_edge)):
                running_soc -= per_edge[idx]
                if running_soc < min_soc_e:
                    violation_idx = idx
                    break

        return selected

    # ------------------------------------------------------------------
    # Pheromone update (Max-Min rule: only best solution deposits)
    # ------------------------------------------------------------------
    def _update_pheromones(self, solutions):
        # Evaporation
        for i in range(len(self.path_tau)):
            self.path_tau[i] *= (1.0 - self.rho)
        for i in range(len(self.station_tau)):
            for j in range(len(self.station_tau[i])):
                self.station_tau[i][j] *= (1.0 - self.rho)

        feasible_sols = [s for s in solutions if s['feasible']]
        if not feasible_sols:
            self._clamp_pheromones()
            return

        best  = min(feasible_sols, key=lambda s: s['total_cost'])
        delta = 1.0 / best['total_cost']
        self.path_tau[best['path_id']] += delta
        for idx in best['selected_indices']:
            if idx < len(self.station_tau[best['path_id']]):
                self.station_tau[best['path_id']][idx] += delta

        self._clamp_pheromones()

    def _clamp_pheromones(self):
        for i in range(len(self.path_tau)):
            self.path_tau[i] = max(self.tau_min, min(self.tau_max, self.path_tau[i]))
        for i in range(len(self.station_tau)):
            for j in range(len(self.station_tau[i])):
                self.station_tau[i][j] = max(self.tau_min,
                                             min(self.tau_max, self.station_tau[i][j]))

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------
    def run(self):
        start_time         = time.time()
        self.best_solution = None
        self.best_cost     = float('inf')
        all_solutions      = []

        for iteration in range(self.max_iter):
            iter_solutions = []
            for _ in range(self.n_ants):
                path_id          = self._select_path()
                selected_indices = self._select_stations(path_id, self.max_stations)
                res              = self._evaluate_solution(path_id, selected_indices)
                iter_solutions.append(res)
                all_solutions.append(res)
                if res['feasible'] and res['total_cost'] < self.best_cost:
                    self.best_cost     = res['total_cost']
                    self.best_solution = res
            self._update_pheromones(iter_solutions)

        # Fallback: if no feasible solution found in any iteration
        if self.best_solution is None:
            if all_solutions:
                self.best_solution = min(all_solutions, key=lambda s: s['total_cost'])
            else:
                path0 = self.all_paths[0]
                self.best_solution = {
                    'nodes':                   path0['path_nodes'],
                    'total_energy_kwh':        path0['detailed_energy']['total_energy_kwh'],
                    'total_distance_km':       path0['length_m'] / 1000,
                    'travel_time_h':           path0['detailed_energy']['total_time_h'],
                    'total_time_h':            path0['detailed_energy']['total_time_h'],
                    'total_charge_kwh':        0,
                    'total_charge_time_h':     0,
                    'total_queue_time_h':      0,
                    'total_cost_usd':          0,
                    'charging_stops':          [],
                    'feasible':                False,
                    'path_id':                 0,
                    'selected_indices':        set(),
                    'regenerative_energy_kwh': path0['detailed_energy'].get('total_regen_kwh', 0),
                    'elevation_gain_m':        path0['detailed_energy'].get('uphill_elevation_m', 0),
                    'elevation_loss_m':        path0['detailed_energy'].get('downhill_elevation_m', 0)
                }

        self.best_solution['method'] = 'MMACO (DC-preferring, fixed feasibility, INR)'
        self.best_solution['time_s'] = time.time() - start_time
        return self.best_solution




# ============================
# MAP VISUALIZATION (unchanged)
# ============================
def get_edge_coordinates(G, u, v):
    edge_data = G.get_edge_data(u, v)
    if edge_data is None:
        return []
    data = next(iter(edge_data.values()))
    if 'geometry' in data and data['geometry'] is not None:
        coords = list(data['geometry'].coords)
        return [(lat, lon) for lon, lat in coords]
    else:
        lat1, lon1 = G.nodes[u]['y'], G.nodes[u]['x']
        lat2, lon2 = G.nodes[v]['y'], G.nodes[v]['x']
        return [(lat1, lon1), (lat2, lon2)]
def plot_route_and_stations(paths, milp_path_id, alns_path_nodes, mmaco_path_nodes,
                            stations, source_coords, dest_coords, output_file, G,
                            visited_station_node_ids=None, mode='all'):
    """
    Plots all candidate paths, three optimal routes, and all charging stations.
    Stations in visited_station_node_ids are shown as orange stars.
    Other stations are colour-coded by technology: green (AC+DC), red (DC), blue (AC).
    """
    if visited_station_node_ids is None:
        visited_station_node_ids = set()

    all_lats = []
    all_lons = []
    for path in paths:
        nodes = path['path_nodes']
        for i in range(len(nodes)-1):
            u, v = nodes[i], nodes[i+1]
            edge_pts = get_edge_coordinates(G, u, v)
            for lat, lon in edge_pts:
                all_lats.append(lat)
                all_lons.append(lon)

    if not all_lats:
        return
    center_lat = (max(all_lats) + min(all_lats)) / 2
    center_lon = (max(all_lons) + min(all_lons)) / 2

    m = folium.Map(location=[center_lat, center_lon], zoom_start=10, control_scale=True)

    # Plot all non-selected paths (grey/coloured)
    if mode == 'all':
        colors = ['gray', 'green', 'purple', 'orange', 'darkred', 'lightred', 'beige', 'darkblue', 'darkgreen', 'cadetblue']
        color_iter = cycle(colors)

        for path in paths:
            if path['id'] == milp_path_id:
                continue
            path_color = next(color_iter)
            full_coords = []
            nodes = path['path_nodes']
            for i in range(len(nodes)-1):
                u, v = nodes[i], nodes[i+1]
                edge_pts = get_edge_coordinates(G, u, v)
                if i == 0:
                    full_coords.extend(edge_pts)
                else:
                    full_coords.extend(edge_pts[1:])
            folium.PolyLine(
                locations=full_coords,
                color=path_color,
                weight=2,
                opacity=0.4,
                popup=f"Path {path['id']} ({path['weight_type']})<br>Distance: {path['length_m']/1000:.2f} km"
            ).add_to(m)

    # MILP route (red)
    if mode in ['all', 'milp']:
        milp_path = next((p for p in paths if p['id'] == milp_path_id), None)
        if milp_path:
            full_coords = []
            nodes = milp_path['path_nodes']
            for i in range(len(nodes)-1):
                u, v = nodes[i], nodes[i+1]
                edge_pts = get_edge_coordinates(G, u, v)
                if i == 0:
                    full_coords.extend(edge_pts)
                else:
                    full_coords.extend(edge_pts[1:])
            folium.PolyLine(
                locations=full_coords,
                color='red',
                weight=6,
                opacity=0.9,
                popup=f"MILP OPTIMAL Path {milp_path['id']} ({milp_path['weight_type']})<br>Distance: {milp_path['length_m']/1000:.2f} km"
            ).add_to(m)

    # ALNS route (blue)
    if mode in ['all', 'alns']:
        if alns_path_nodes:
            full_coords = []
            for i in range(len(alns_path_nodes)-1):
                u, v = alns_path_nodes[i], alns_path_nodes[i+1]
                edge_pts = get_edge_coordinates(G, u, v)
                if i == 0:
                    full_coords.extend(edge_pts)
                else:
                    full_coords.extend(edge_pts[1:])
            folium.PolyLine(
                locations=full_coords,
                color='blue',
                weight=5,
                opacity=0.8,
                popup=f"ALNS OPTIMAL Route<br>Distance: {sum(geodesic((G.nodes[alns_path_nodes[j]]['y'], G.nodes[alns_path_nodes[j]]['x']), (G.nodes[alns_path_nodes[j+1]]['y'], G.nodes[alns_path_nodes[j+1]]['x'])).km for j in range(len(alns_path_nodes)-1)):.2f} km"
            ).add_to(m)

    # MMACO route (green)
    if mode in ['all', 'mmaco']:
        if mmaco_path_nodes:
            full_coords = []
            for i in range(len(mmaco_path_nodes)-1):
                u, v = mmaco_path_nodes[i], mmaco_path_nodes[i+1]
                edge_pts = get_edge_coordinates(G, u, v)
                if i == 0:
                    full_coords.extend(edge_pts)
                else:
                    full_coords.extend(edge_pts[1:])
            folium.PolyLine(
                locations=full_coords,
                color='green',
                weight=5,
                opacity=0.8,
                popup=f"MMACO Route<br>Distance: {sum(geodesic((G.nodes[mmaco_path_nodes[j]]['y'], G.nodes[mmaco_path_nodes[j]]['x']), (G.nodes[mmaco_path_nodes[j+1]]['y'], G.nodes[mmaco_path_nodes[j+1]]['x'])).km for j in range(len(mmaco_path_nodes)-1)):.2f} km"
            ).add_to(m)

    # Plot charging stations
    for station in stations:
        node_id = station['node_id']
        techs = station['tech_types']

        if node_id in visited_station_node_ids:
            # Visited station: orange star
            icon_color = 'orange'
            icon = 'star'
            prefix = 'fa'
            popup_extra = "<br><b>[Power] Visited in optimal solution</b>"
        else:
            # Non-visited station: all blue
            icon_color = 'blue'
            icon = 'bolt'
            prefix = 'fa'
            popup_extra = ""

        folium.Marker(
            location=[station['latitude'], station['longitude']],
            popup=f"<b>{station['name']}</b><br>Max Rate: {station['max_rate_kw']} kW<br>Tech: {', '.join(station['tech_types'])}<br>Cost: INR {station['cost_per_kwh']:.2f}/kWh{popup_extra}",
            icon=folium.Icon(color=icon_color, icon=icon, prefix=prefix)
        ).add_to(m)

    # Start and destination markers
    folium.Marker(
        location=source_coords,
        popup=f"<b>Start</b><br>{SOURCE_LOCATION}",
        icon=folium.Icon(color='green', icon='play', prefix='fa')
    ).add_to(m)
    folium.Marker(
        location=dest_coords,
        popup=f"<b>Destination</b><br>{DEST_LOCATION}",
        icon=folium.Icon(color='red', icon='flag-checkered', prefix='fa')
    ).add_to(m)

    m.save(output_file)
    print(f"  * Map saved to {output_file}")


# ============================
# MAIN EXECUTION (unchanged except we now use the DC-preferring classes)
#
def run_optimization(source, dest, vehicle_model, preference, initial_soc_pct=90.0, arrival_soc_pct=10.0, max_detour_km=5.0, ac_on=False, progress_callback=None):
    def _log(msg):
        print(msg)
        if progress_callback:
            progress_callback(msg)

    global SOURCE_LOCATION, DEST_LOCATION, SELECTED_VEHICLE_MODEL, VEHICLE, MAX_DETOUR_KM
    SOURCE_LOCATION = source
    DEST_LOCATION = dest
    SELECTED_VEHICLE_MODEL = vehicle_model
    MAX_DETOUR_KM = max_detour_km

    if SELECTED_VEHICLE_MODEL in VEHICLE_MODELS:
        VEHICLE = VehicleConfig(**VEHICLE_MODELS[SELECTED_VEHICLE_MODEL])
    else:
        VEHICLE = VehicleConfig()
    
    # Apply user overrides
    VEHICLE.initial_soc = initial_soc_pct / 100.0
    VEHICLE.arrival_reserve_kwh = VEHICLE.battery_capacity_kwh * (arrival_soc_pct / 100.0)
    # Ensure min_soc isn't larger than initial_soc or arrival_reserve_pct
    VEHICLE.min_soc = min(VEHICLE.min_soc, VEHICLE.initial_soc, arrival_soc_pct / 100.0)
    # Ensure min_soc isn't larger than initial_soc or arrival_reserve_pct
    VEHICLE.min_soc = min(VEHICLE.min_soc, VEHICLE.initial_soc, arrival_soc_pct / 100.0)
    VEHICLE.auxiliary_power_kw = 2.5 if ac_on else 0.5
    
    print("=" * 80)
    print("COMPREHENSIVE EV ROUTE OPTIMIZER WITH MILP vs ALNS vs MMACO (DC-PREFERRING)")
    print("=" * 80)
    print(f"Source: {SOURCE_LOCATION}")
    print(f"Destination: {DEST_LOCATION}")
    print(f"Vehicle Model: {SELECTED_VEHICLE_MODEL}")
    print(f"Battery Capacity: {VEHICLE.battery_capacity_kwh} kWh")
    print(f"Initial SOC: {VEHICLE.initial_soc*100:.0f}%")
    print("=" * 80)

    start_time = time.time()

    _log(f"\n[1] Geocoding origin and destination...")
    from geopy.geocoders import Nominatim
    geolocator = Nominatim(user_agent="ev_optimizer")
    
    try:
        orig_loc = geolocator.geocode(source)
        dest_loc = geolocator.geocode(dest)
        if not orig_loc or not dest_loc:
            raise Exception("Could not geocode origin or destination.")
        source_coords = (orig_loc.latitude, orig_loc.longitude)
        dest_coords = (dest_loc.latitude, dest_loc.longitude)
    except Exception as e:
        _log(f"Geocoding failed: {e}. Falling back to default Kottayam-Vagamon coordinates.")
        source_coords = (9.5916, 76.5222)   # Kottayam
        dest_coords   = (9.6860, 76.9050)   # Vagamon

    _log("\n[2] Retrieving road network for region...")
    north = max(source_coords[0], dest_coords[0])
    south = min(source_coords[0], dest_coords[0])
    east = max(source_coords[1], dest_coords[1])
    west = min(source_coords[1], dest_coords[1])
    
    G = get_or_load_graph(north, south, east, west)
    if G is None:
        _log("Failed to load or fetch road network.")
        return
    print(f"  Source coordinates: {source_coords}")
    print(f"  Destination coordinates: {dest_coords}")

    _log("\n[3] Finding nearest graph nodes...")
    try:
        source_node = ox.distance.nearest_nodes(G, source_coords[1], source_coords[0])
        dest_node = ox.distance.nearest_nodes(G, dest_coords[1], dest_coords[0])
        print(f"  Source node: {source_node}")
        print(f"  Destination node: {dest_node}")
        source_elev = G.nodes[source_node].get('elevation', 0)
        dest_elev = G.nodes[dest_node].get('elevation', 0)
        print(f"  Elevation difference: {dest_elev - source_elev:.1f} m")
    except Exception as e:
        print(f"Error finding nodes: {e}")
        return

    _log("\n[4] Getting weather data...")
    weather_service = WeatherService(OPENWEATHER_API_KEY)
    mid_lat = (source_coords[0] + dest_coords[0]) / 2
    mid_lon = (source_coords[1] + dest_coords[1]) / 2
    weather_data = weather_service.get_weather(mid_lat, mid_lon)
    print(f"  Temperature: {weather_data['temperature_c']:.1f}degC")
    print(f"  Road condition: {weather_data['road_condition']}")
    print(f"  Wind speed: {weather_data['wind_speed_mps']:.1f} m/s")
    print(f"  Wind direction: {weather_data['wind_direction_deg']:.0f}deg")

    _log("\n[4a] Precomputing static energy consumption for all edges...")
    energy_calc = EnergyCalculator(VEHICLE, weather_service)
    edge_count = 0
    for u, v, k, data in G.edges(keys=True, data=True):
        result = energy_calc.calculate_edge_energy_simplified(u, v, G, weather_data, previous_speed=0, override_speed=None)
        G[u][v][k]['energy_consumption'] = result['energy_kwh']
        G[u][v][k]['travel_time_s'] = result['travel_time_s']
        G[u][v][k]['distance_m'] = result['distance_m']
        edge_count += 1
    print(f"  Energy precomputed for {edge_count} edges.")

    _log("\n[5] Finding unique paths (using all 26 road type groups and energy weight)...")
    path_finder = PathFinder(G)
    unique_paths = path_finder.find_unique_paths(source_node, dest_node, max_paths=20)
    print(f"  Found {len(unique_paths)} unique paths")
    if not unique_paths:
        print("Error: No paths found")
        return
    print("\nPath Summary:")
    print("-" * 80)
    for path in unique_paths:
        print(f"  Path {path['id']}: {path['weight_type']} - {path['length_m']/1000:.2f} km - {len(path['road_types'])} road types")

    _log("\n[6] Calculating detailed energy with static speeds (Google API skipped)...")
    paths_with_energy = []
    traffic_service = None

    for i, path in enumerate(unique_paths):
        print(f"\n  Processing path {i+1}/{len(unique_paths)}...")
        speeds = []
        print("    Using static speeds.")
        detailed = energy_calc.calculate_path_energy_detailed(
            path['path_nodes'], G, weather_data, edge_speeds=speeds
        )
        path['detailed_energy'] = detailed
        path['energy_data'] = {
            'total_energy_kwh': detailed['total_energy_kwh'],
            'total_time_h': detailed['total_time_h'],
            'total_regen_kwh': detailed['total_regen_kwh'],
            'uphill_elevation_m': detailed['uphill_elevation_m'],
            'downhill_elevation_m': detailed['downhill_elevation_m'],
            'regen_percentage': detailed['regen_percentage']
        }
        paths_with_energy.append(path)
        print(f"    Total energy: {detailed['total_energy_kwh']:.3f} kWh")
        print(f"    Regenerative: {detailed['total_regen_kwh']:.3f} kWh ({detailed['regen_percentage']:.1f}%)")
        print(f"    Uphill: {detailed['uphill_elevation_m']:.1f} m, Downhill: {detailed['downhill_elevation_m']:.1f} m")

    _log("\n[7] Fetching charging stations per path corridor (async)...")
    station_manager = ChargingStationManager(OCM_API_KEY)
    all_stations_dict = {}

    async def fetch_for_path(path):
        coords = path['path_coords']
        lats = [c[0] for c in coords]
        lons = [c[1] for c in coords]
        buffer_deg = MAX_DETOUR_KM / 111.0
        north = max(lats) + buffer_deg
        south = min(lats) - buffer_deg
        east = max(lons) + buffer_deg
        west = min(lons) - buffer_deg
        stations = await station_manager.fetch_stations_async(north, south, east, west, max_results=50)
        return stations

    async def fetch_all():
        tasks = [fetch_for_path(path) for path in paths_with_energy]
        results = await asyncio.gather(*tasks)
        combined = {}
        for station_list in results:
            for s in station_list:
                combined[s['id']] = s
        return list(combined.values())

    all_stations = asyncio.run(fetch_all())
    print(f"  Total unique stations fetched from all path corridors: {len(all_stations)}")

    mapped_stations = station_manager.map_to_graph(G, all_stations)
    print(f"  Successfully mapped {len(mapped_stations)} stations to graph nodes.")
    if len(mapped_stations) == 0:
        print("      WARNING: No charging stations found in the path corridors.")
    else:
        ac_stations = sum(1 for s in mapped_stations if 'AC' in s['tech_types'])
        dc_stations = sum(1 for s in mapped_stations if 'DC' in s['tech_types'])
        print(f"    - AC stations: {ac_stations}")
        print(f"    - DC stations: {dc_stations}")

    for path in paths_with_energy:
        stations_on_path = station_manager.find_stations_on_path(path['path_nodes'])
        path['stations_on_path'] = stations_on_path

    _log("\n[7b] Computing detour candidates for each path (corridor filter)...")
    add_detour_stations_to_paths(paths_with_energy, station_manager, G, energy_calc, weather_data, max_detour_km=MAX_DETOUR_KM)

    _log("\n[8] Running comprehensive MILP optimization with per-edge data and detours (real stations only)...")
    milp_optimizer = ComprehensiveMILPOptimizerLinear(
        paths_with_energy=paths_with_energy,
        charging_stations=mapped_stations,
        vehicle_config=VEHICLE,
        source_node=source_node,
        dest_node=dest_node,
        weather_data=weather_data,
        graph=G,
        station_manager=station_manager,
        traffic_service=traffic_service
    )
    milp_solution = milp_optimizer.solve(time_limit=MILP_TIME_LIMIT)

    _log("\n[9] Running True ALNS heuristic (adaptive large neighborhood search with dynamic charging)...")
    alns = TrueALNSOptimizer(
        all_paths=paths_with_energy,
        G=G,
        vehicle_config=VEHICLE,
        energy_calc=energy_calc,
        weather=weather_data,
        max_iter=500,
        temp_initial=100.0,
        cooling_rate=0.995,
        max_detour_km=MAX_DETOUR_KM
    )
    best_energy_path_id = min(range(len(paths_with_energy)), key=lambda i: paths_with_energy[i]['detailed_energy']['total_energy_kwh'])
    alns_solution = alns.run(initial_path_id=best_energy_path_id, initial_selected=set())

    _log("\n[10] Running MMACO (Max-Min Ant Colony Optimization)...")
    mmaco = MMACOOptimizer(
        all_paths=paths_with_energy,
        G=G,
        vehicle_config=VEHICLE,
        energy_calc=energy_calc,
        weather=weather_data,
        n_ants=10,
        max_iter=100,
        rho=0.1,
        alpha=1.0,
        beta=2.0,
        tau_min=0.01,
        tau_max=10.0,
        max_stations=MAX_STATION_VISITS,
        max_detour_km=MAX_DETOUR_KM
    )
    mmaco_solution = mmaco.run()

    # ---------- PRINT COMPARISON TABLE ----------
    _log("\n" + "="*80)
    _log("MILP vs ALNS vs MMACO COMPARISON (Optimization Complete)")
    _log("="*80)
    milp_energy = milp_solution.get('total_energy_kwh', 0)
    milp_cost = milp_solution.get('total_cost_usd', 0)
    milp_time = milp_solution.get('total_time_h', 0)
    alns_energy = alns_solution['total_energy_kwh']
    alns_cost = alns_solution['total_cost_usd']
    alns_time = alns_solution['total_time_h']
    mmaco_energy = mmaco_solution.get('total_energy_kwh', 0)
    mmaco_cost = mmaco_solution.get('total_cost_usd', 0)
    mmaco_time = mmaco_solution.get('total_time_h', 0)

    alns_compute = alns_solution.get('time_s', 0)
    milp_compute = milp_solution.get('time_s', 0)
    mmaco_compute = mmaco_solution.get('time_s', 0)

    results_table = [
        ["Metric", "MILP (Exact)", "True ALNS (Heuristic)", "MMACO (Ant Colony)"],
        ["Computation Time", f"{milp_compute:.2f} s", f"{alns_compute:.4f} s", f"{mmaco_compute:.2f} s"],
        ["Total Energy", f"{milp_energy:.2f} kWh", f"{alns_energy:.2f} kWh", f"{mmaco_energy:.2f} kWh"],
        ["Total Cost", f"INR {milp_cost:.2f}", f"INR {alns_cost:.2f}", f"INR {mmaco_cost:.2f}"],
        ["Remaining SoC %", f"{milp_solution.get('arrival_soc', 0)*100:.1f}%", f"{alns_solution.get('final_soc_pct', 0)*100:.1f}%", f"{mmaco_solution.get('final_soc_pct', 0)*100:.1f}%"],
        ["Total Time (travel+charge)", f"{milp_time:.2f} h", f"{alns_time:.2f} h", f"{mmaco_time:.2f} h"],
        ["Feasible", str(milp_solution.get('feasible', False)), str(alns_solution.get('feasible', False)), str(mmaco_solution.get('feasible', False))],
        ["Optimality", "Guaranteed (within gap)", "Local / Near-Optimal", "Metaheuristic (no guarantee)"]
    ]
    print(tabulate(results_table, headers="firstrow", tablefmt="grid"))

    if alns_compute > 0:
        speedup = milp_compute / alns_compute if alns_compute > 0 else float('inf')
        print(f"\n[RESEARCH NOTE]: ALNS was {speedup:.1f}x faster than MILP.")
    if mmaco_compute > 0:
        speedup_mmaco = milp_compute / mmaco_compute if mmaco_compute > 0 else float('inf')
        print(f"  MMACO was {speedup_mmaco:.1f}x faster than MILP.")
    if milp_energy > 0:
        energy_diff_alns = ((alns_energy - milp_energy) / milp_energy) * 100
        energy_diff_mmaco = ((mmaco_energy - milp_energy) / milp_energy) * 100
        print(f"  MILP achieved {energy_diff_alns:.1f}% lower energy than ALNS, {energy_diff_mmaco:.1f}% lower than MMACO.")

    # ---------- PRINT DETAILED RESULTS ----------
    print("\n" + "="*80)
    print("MILP DETAILED RESULTS")
    print("="*80)
    print(f"\nSolution Status: {milp_solution['status']}")
    if 'selected_path' in milp_solution:
        path = milp_solution['selected_path']
        print(f"\nSelected Route:")
        print(f"  - Path ID: {path['id']} ({path['weight_type']})")
        print(f"  - Distance: {milp_solution['total_distance_km']:.2f} km")
        print(f"  - Energy Consumption: {milp_solution['total_energy_kwh']:.2f} kWh")
        print(f"  - Regenerative Energy: {milp_solution['regenerative_energy_kwh']:.2f} kWh")
        print(f"  - Travel Time (driving): {milp_solution['travel_time_h']:.2f} hours")
        print(f"  - Detour Time: {milp_solution.get('total_detour_time_h', 0):.2f} hours")
        print(f"  - Elevation Gain: {milp_solution['elevation_gain_m']:.1f} m")
        print(f"  - Elevation Loss: {milp_solution['elevation_loss_m']:.1f} m")
        if milp_solution.get('charging_stops'):
            print(f"\nCharging Stops ({len(milp_solution['charging_stops'])}):")
            for i, stop in enumerate(milp_solution['charging_stops'], 1):
                detour_info = f" (detour: {stop['detour_time']:.2f}h)" if stop.get('detour_time',0)>0 else ""
                print(f"  {i}. {stop['station']['name']}{detour_info}")
                print(f"     - Charge: {stop['charge_kwh']:.1f} kWh")
                print(f"     - Charge Time: {stop['charge_time_h']:.2f} hours")
                print(f"     - Technology: {stop['technology']}")
                print(f"     - Cost: INR {stop['cost_usd']:.2f}")
        else:
            print(f"\nNo charging stops required!")
        print(f"\nTotal Summary:")
        print(f"  - Total Time (drive + detour + charge + queue): {milp_solution['total_time_h']:.2f} hours")
        print(f"  - Total Charging Cost: INR {milp_solution['total_cost_usd']:.2f}")

    print("\n" + "="*80)
    print("TRUE ALNS DETAILED RESULTS")
    print("="*80)
    print(f"\nSolution Status: Adaptive Large Neighborhood Search with dynamic charging")
    print(f"\nSelected Route (repaired from best energy path):")
    print(f"  - Distance: {alns_solution['total_distance_km']:.2f} km")
    print(f"  - Energy Consumption: {alns_solution['total_energy_kwh']:.2f} kWh")
    print(f"  - Regenerative Energy: {alns_solution.get('regenerative_energy_kwh',0):.2f} kWh")
    print(f"  - Travel Time (driving): {alns_solution['travel_time_h']:.2f} hours")
    print(f"  - Elevation Gain: {alns_solution.get('elevation_gain_m',0):.1f} m")
    print(f"  - Elevation Loss: {alns_solution.get('elevation_loss_m',0):.1f} m")
    if alns_solution.get('charging_stops'):
        print(f"\nCharging Stops ({len(alns_solution['charging_stops'])}):")
        for i, stop in enumerate(alns_solution['charging_stops'], 1):
            print(f"  {i}. {stop['station']['name']}")
            print(f"     - Charge: {stop['charge_kwh']:.1f} kWh")
            print(f"     - Charge Time: {stop['charge_time_h']:.2f} hours")
            print(f"     - Queue Time: {stop['queue_time_h']:.2f} h")
            print(f"     - Technology: {stop['technology']}")
            print(f"     - Cost: INR {stop['cost_usd']:.2f}")
    else:
        print(f"\nNo charging stops required!")
    print(f"\nTotal Summary:")
    print(f"  - Total Time (drive + charge + queue + service): {alns_solution['total_time_h']:.2f} hours")
    print(f"  - Total Charging Cost: INR {alns_solution['total_cost_usd']:.2f}")

    print("\n" + "="*80)
    print("MMACO DETAILED RESULTS")
    print("="*80)
    print(f"\nSolution Status: Max-Min Ant System with dynamic charging")
    print(f"\nSelected Route (ant colony optimisation):")
    print(f"  - Distance: {mmaco_solution['total_distance_km']:.2f} km")
    print(f"  - Energy Consumption: {mmaco_solution['total_energy_kwh']:.2f} kWh")
    print(f"  - Regenerative Energy: {mmaco_solution.get('regenerative_energy_kwh',0):.2f} kWh")
    print(f"  - Travel Time (driving): {mmaco_solution['travel_time_h']:.2f} hours")
    print(f"  - Elevation Gain: {mmaco_solution.get('elevation_gain_m',0):.1f} m")
    print(f"  - Elevation Loss: {mmaco_solution.get('elevation_loss_m',0):.1f} m")
    if mmaco_solution.get('charging_stops'):
        print(f"\nCharging Stops ({len(mmaco_solution['charging_stops'])}):")
        for i, stop in enumerate(mmaco_solution['charging_stops'], 1):
            print(f"  {i}. {stop['station']['name']}")
            print(f"     - Charge: {stop['charge_kwh']:.1f} kWh")
            print(f"     - Charge Time: {stop['charge_time_h']:.2f} hours")
            print(f"     - Queue Time: {stop['queue_time_h']:.2f} h")
            print(f"     - Technology: {stop['technology']}")
            print(f"     - Cost: INR {stop['cost_usd']:.2f}")
    else:
        print(f"\nNo charging stops required!")
    print(f"\nTotal Summary:")
    print(f"  - Total Time (drive + charge + queue + service): {mmaco_solution['total_time_h']:.2f} hours")
    print(f"  - Total Charging Cost: INR {mmaco_solution['total_cost_usd']:.2f}")

    # ---------- SAVE RESULTS ----------
    print("\n[11] Saving results...")
    paths_data = []
    for path in paths_with_energy:
        detailed = path['detailed_energy']
        paths_data.append({
            'Path_ID': path['id'],
            'Weight_Type': path['weight_type'],
            'Road_Types': ','.join(path['road_types'][:3]),
            'Distance_km': path['length_m'] / 1000,
            'Energy_kWh': detailed['total_energy_kwh'],
            'Regen_Energy_kWh': detailed.get('total_regen_kwh', 0),
            'Net_Energy_kWh': detailed['total_energy_kwh'] - detailed.get('total_regen_kwh', 0),
            'Regen_Percentage': detailed.get('regen_percentage', 0),
            'Time_h': detailed['total_time_h'],
            'Elevation_Gain_m': detailed.get('uphill_elevation_m', 0),
            'Elevation_Loss_m': detailed.get('downhill_elevation_m', 0),
            'Energy_per_km_Wh': (detailed['total_energy_kwh'] / (path['length_m'] / 1000)) * 1000,
            'Path_Hash': path['hash'],
            'Selected_MILP': 'Yes' if path['id'] == milp_solution.get('selected_path', {}).get('id', -1) else 'No'
        })
    df_paths = pd.DataFrame(paths_data)
    df_paths.to_csv(OUTPUT_DIR / "all_paths_analysis.csv", index=False)
    print(f"  * Saved {len(paths_data)} paths to all_paths_analysis.csv")

    if mapped_stations:
        stations_data = []
        for station in mapped_stations:
            stations_data.append({
                'Station_ID': station['id'],
                'Name': station['name'],
                'Latitude': station['latitude'],
                'Longitude': station['longitude'],
                'Node_ID': station['node_id'],
                'Max_Rate_kW': station['max_rate_kw'],
                'Technologies': ','.join(station['tech_types']),
                'AC_Compatible': station['tech_compatibility'].get('AC', 0),
                'DC_Compatible': station['tech_compatibility'].get('DC', 0),
                'Cost_per_kWh': station['cost_per_kwh'],
                'Queue_Time_h': station['queue_time_h'],
                'Operator': station['operator']
            })
        df_stations = pd.DataFrame(stations_data)
        df_stations.to_csv(OUTPUT_DIR / "charging_stations.csv", index=False)
        print(f"  * Saved {len(stations_data)} stations to charging_stations.csv")

    # ---------- COLLECT VISITED STATION IDs ----------
    visited_station_ids = set()
    
    # Collect all nodes present in the final routes
    route_nodes = set()
    if milp_solution and 'path' in milp_solution:
        route_nodes.update(milp_solution['path'])
    if alns_solution and 'nodes' in alns_solution:
        route_nodes.update(alns_solution['nodes'])
    if mmaco_solution and 'nodes' in mmaco_solution:
        route_nodes.update(mmaco_solution['nodes'])
        
    for station in mapped_stations:
        if station['node_id'] in route_nodes:
            visited_station_ids.add(station['node_id'])

    # ---------- GENERATE MAP WITH ALL THREE ROUTES ----------
    print("\n[12] Generating map with all paths, MILP route (RED), ALNS route (BLUE), and MMACO route (GREEN)...")
    
    modes = ['all', 'milp', 'alns', 'mmaco']
    map_files = {}
    
    for mode in modes:
        map_file = OUTPUT_DIR / f"routes_map_{mode}.html"
        plot_route_and_stations(
            paths=paths_with_energy,
            milp_path_id=milp_solution.get('selected_path', {}).get('id', -1),
            alns_path_nodes=alns_solution['nodes'],
            mmaco_path_nodes=mmaco_solution['nodes'],
            stations=mapped_stations,
            source_coords=source_coords,
            dest_coords=dest_coords,
            output_file=map_file,
            G=G,
            visited_station_node_ids=visited_station_ids,
            mode=mode
        )
        map_files[mode] = f"/results/routes_map_{mode}.html"

    elapsed_time = time.time() - start_time
    print(f"\nTotal execution time: {elapsed_time:.1f} seconds")
    print(f"\nResults saved to: {OUTPUT_DIR}")

    print("\n" + "=" * 80)
    print("IMPLEMENTED FEATURES (including DC preference):")
    print("=" * 80)
    print("* Path selection constraint (Sum x_p = 1)")
    print("* Station visit constraints (only stations on selected path)")
    print("* Technology compatibility constraints (z_s,tech    _s,tech)")
    print("* Technology selection constraints (Sum_tech z_s,tech = y_s)")
    print("* Charging time and amount constraints with efficiency")
    print("* Minimum charging time constraint (implicit)")
    print("* Energy balance with regenerative braking and arrival reserve (per-edge)")
    print("* Maximum travel time constraint with queue time")
    print("* Maximum station visits constraint")
    print("* Battery capacity and SoC constraints")
    print("* Service time at nodes")
    print("* Time consistency constraints")
    print("* Start time = 0 and arrival time   T_max")
    print("* Multi-objective optimization ( E +  D +  T +  C)")
    print("* Elevation-aware energy calculation (per edge)")
    print("* Weather-aware energy calculation (per edge)")
    print("* Real-time traffic integration (per-edge speeds fetched asynchronously)")
    print("* Detour to off-path stations (up to MAX_DETOUR_KM)")
    print("* Corridor-based station filter (Shapely)")
    print("* MILP heuristic with real-station-only fallback")
    print("* Charging stations fetched only for unique paths")
    print("* No dummy stations - only real OCM stations")
    print("* Map uses exact road geometry (edge 'geometry' attribute)")
    print("* Backtracking extended to up to 3 previous edges")
    print("* True ALNS heuristic with pre-computed detour candidates and path switching")
    print("* ALNS uses dynamic charging (charges exactly the needed amount, respects battery capacity)")
    print("* MMACO (Max-Min Ant Colony Optimization) with dynamic charging")
    print("* Map shows MILP route in RED, ALNS route in BLUE, MMACO route in GREEN")
    print("* **DC PREFERENCE**: All methods prioritise DC charging stations when available")
    print("=" * 80)
    
    return {
        "milp": {"time": milp_compute, "energy": milp_energy, "cost": milp_cost, "total_time": milp_time, "feasible": milp_solution.get('feasible', False)},
        "alns": {"time": alns_compute, "energy": alns_energy, "cost": alns_cost, "total_time": alns_time, "feasible": alns_solution.get('feasible', False)},
        "mmaco": {"time": mmaco_compute, "energy": mmaco_energy, "cost": mmaco_cost, "total_time": mmaco_time, "feasible": mmaco_solution.get('feasible', False)},
        "results_table": results_table,
        "map_urls": map_files,
        "csv_paths_url": "/api/download/all_paths_analysis.csv",
        "csv_stations_url": "/api/download/charging_stations.csv"
    }

if __name__ == "__main__":
    try:
        run_optimization(SOURCE_LOCATION, DEST_LOCATION, SELECTED_VEHICLE_MODEL, "balanced")
    except KeyboardInterrupt:
        print("\n\nOptimization interrupted.")
    except Exception as e:
        print(f"\n\nError during optimization: {e}")
        import traceback
        traceback.print_exc()
        print("\nPlease check your API keys and internet connection.")