
from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from graph import generate_city_graph, k_shortest_paths, graph_to_json

from evpm import EVPM
from milp_selection import select_best_route

# Build city graph at startup
G = generate_city_graph()
app = FastAPI()
evpm = EVPM()

# CORS
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"]
)

@app.get("/graph")
def get_graph():
    graph_data = graph_to_json(G)
    return graph_data


from milp_selection import select_best_route


from fastapi import Query

@app.get("/route")
def compute_route(start: str, end: str = Query(None), dest: str = Query(None), mode: str = "time"):
    end_node = end if end is not None else dest
    if not start or not end_node:
        raise HTTPException(status_code=400, detail="Missing start or end node")
    
    try:
        paths = k_shortest_paths(G, start, end_node, k=6)
    except Exception as e:
        paths = []
    
    if not paths:
        return {
            "best": None,
            "all": [],
            "error": "unreachable",
            "error_reason": "Start and destination nodes are not connected in the graph",
            "reachable_nodes": []
        }
    
    veh_params = {
        "battery_kwh": 100.0,
        "initial_soc_kwh": 50.0,
        "consumption_kwh_per_km": 0.1,
        "max_charge_power_kw": 50.0
    }
    
    best, all_results = select_best_route(G, paths, mode=mode, veh_params=veh_params)
    
    if best is None and mode == "safety":
        print(f"Safety mode failed for paths, falling back to time mode")
        best, all_results = select_best_route(G, paths, mode="time", veh_params=veh_params)

    def stringify_ids(result):
        if not result:
            return result
        result = result.copy()
        if "path" in result:
            result["path"] = [str(x) for x in result["path"]]
        if "per_node_report" in result:
            for node in result["per_node_report"]:
                node["node"] = str(node["node"])
        return result
    
   
    veh_params_reachable = {
        "battery_kwh": 60.0,
        "initial_soc_kwh": 30.0,
        "consumption_kwh_per_km": 0.18,
        "max_charge_power_kw": 50.0
    }
    reachable = compute_reachable_nodes(G, start, veh_params=veh_params_reachable)
    
    
    if best is None:
        return {
            "best": None,
            "all": [stringify_ids(r) for r in all_results],
            "error": "battery_constraint",
            "error_reason": "Destination unreachable with current battery constraints",
            "reachable_nodes": reachable
        }
    
    return {
        "best": stringify_ids(best),
        "all": [stringify_ids(r) for r in all_results],
        "error": None,
        "reachable_nodes": reachable
    }

def compute_reachable_nodes(G, start, veh_params):
    """
    Computes which nodes are reachable from start given battery constraints.
    Returns list of reachable node IDs.
    """
    from milp_selection import _edge_energy
    
    battery_cap = veh_params["battery_kwh"]
    soc0 = veh_params["initial_soc_kwh"]
    min_reserve = veh_params.get("min_soc_reserve_kwh", 0.0)
    
    reachable = set([start])
    to_visit = [start]
    visited = set()
    
    while to_visit:
        current = to_visit.pop(0)
        if current in visited:
            continue
        visited.add(current)
        
        
        for neighbor in G.neighbors(current):
            if neighbor not in reachable:
                energy_needed = _edge_energy(G, current, neighbor, veh_params)
               
                if energy_needed <= battery_cap - min_reserve:
                    reachable.add(neighbor)
                    to_visit.append(neighbor)
    
    return list(reachable)

