#pragma once
// The road network: read it from an OpenStreetMap file and search it.

#include <osmium/io/pbf_input.hpp>
#include <osmium/osm/node.hpp>
#include <osmium/osm/way.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <limits>
#include <numbers>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

// road classes
struct RoadClass{
    std::string_view tag;
    float width;     // 1920x1080p 
    float street;    
    float explored;  
};

inline constexpr RoadClass kRoads[] ={
    {"motorway", 1.90f, 1.00f, 1.00f},      {"motorway_link", 1.00f, 0.66f, 1.00f},
    {"trunk", 1.90f, 1.00f, 1.00f},         {"trunk_link", 1.00f, 0.66f, 1.00f},
    {"primary", 1.70f, 1.00f, 1.00f},       {"primary_link", 1.00f, 0.66f, 1.00f},
    {"secondary", 1.45f, 0.85f, 1.00f},     {"secondary_link", 1.00f, 0.66f, 1.00f},
    {"tertiary", 1.25f, 0.72f, 1.00f},      {"tertiary_link", 1.00f, 0.66f, 1.00f},
    {"unclassified", 0.95f, 0.66f, 1.00f},  {"residential", 0.95f, 0.66f, 1.00f},
    {"living_street", 0.95f, 0.66f, 1.00f}, {"road", 0.95f, 0.66f, 1.00f},
    {"service", 0.70f, 0.42f, 0.70f},       {"track", 0.55f, 0.24f, 0.55f},
};

// graph

struct Point{ //mercator on screen
    float x = 0.0f;
    float y = 0.0f;

    float distance_to(const Point& other) const {
        return std::hypot(other.x - x, other.y - y);
    }
};

struct Edge{
    int from = 0;
    int to = 0;
    float length = 0.0f;  // metres
    int road = 0;  
};

struct Map{
    std::vector<Point> points;
    std::vector<Edge> edges;           
    std::vector<int> first;  
    double origin_x = 0.0;             
    double origin_y = 0.0;
    double latitude = 0.0;             
    double north_latitude = -90.0;
    std::optional<Point> city;
};

// geography

constexpr double kEarthRadius = 6371008.8;  // metres

inline double radians(double degrees){
    return degrees*std::numbers::pi/180.0;
}
struct Position{
    double x;  // to east
    double y;  // to north
};

struct Location{
    double lat;
    double lon;

    double distance_to(const Location& other)const{
        double north = radians(other.lat-lat)*kEarthRadius;
        double east = radians(other.lon-lon)*kEarthRadius*std::cos(radians(lat));
        return std::sqrt(north*north+east*east);
    }

    Position mercator()const{
        double x = kEarthRadius*radians(lon);
        double y = kEarthRadius*std::log(std::tan(std::numbers::pi/4+radians(lat)/2));
        return {x, y};
    }

    // from topleft
    Point to_point(const Map& map)const{
        Position p = mercator();
        float x = float(p.x-map.origin_x);
        float y = float(map.origin_y-p.y);  
        return {x, y};
    }
};
// reading the map file

struct Road{
    std::vector<std::int64_t> nodes;  
    int type = 0;                    
    int direction = 0;                
};

// -1: not a road for cars
int road_index(std::string_view tag){
    for(int i = 0; i < std::size(kRoads); i++){
        if(kRoads[i].tag == tag) return i;
    }
    return -1;
}

int direction_of(const osmium::Way& way, int type){
    std::string_view oneway = way.tags().get_value_by_key("oneway", "");
    if((oneway=="yes")||(oneway=="true")||(oneway=="1")) return 1;
    if(oneway == "-1") return -1;
    if(!oneway.empty()) return 0;
    if(kRoads[type].tag.starts_with("motorway")) return 1;
    if(way.tags().has_tag("junction", "roundabout")) return 1;
    return 0;
}

std::vector<Road> read_roads(const std::string& path){
    std::vector<Road> roads;
    osmium::io::Reader reader(path, osmium::osm_entity_bits::way);
    while(osmium::memory::Buffer buffer = reader.read()){
        for(const osmium::Way& way : buffer.select<osmium::Way>()){
            int type = road_index(way.tags().get_value_by_key("highway", ""));
            if(type < 0) continue;
            Road result;
            result.type = type;
            result.direction = direction_of(way, type);
            for(const osmium::NodeRef& node : way.nodes()){
                result.nodes.push_back(node.ref());
            }
            roads.push_back(result);
        }
    }
    reader.close();
    return roads;
}


struct NodeData{
    std::vector<Location> places;            
    std::unordered_map<std::int64_t, int> index;  
    std::optional<Location> city;                 
};

NodeData read_nodes(const std::string& path, const std::vector<Road>& roads){
    NodeData nodes;
    for(const Road& road : roads){
        for(std::int64_t id : road.nodes) nodes.index[id] = -1;
    }
    int city_population = -1;
    osmium::io::Reader reader(path, osmium::osm_entity_bits::node);
    while(osmium::memory::Buffer buffer = reader.read()){
        for(const osmium::Node& node : buffer.select<osmium::Node>()){
            Location place{node.location().lat(), node.location().lon()};
            if(node.tags().has_tag("place", "city")){
                int population = std::atoi(node.tags().get_value_by_key("population", "0"));
                if(population > city_population){
                    city_population = population;
                    nodes.city = place;
                }
            }
            auto wanted = nodes.index.find(node.id());
            if (wanted == nodes.index.end()) continue;
            wanted->second = int(nodes.places.size());
            nodes.places.push_back(place);
        }
    }
    reader.close();
    return nodes;
}

// building the map

inline void index_edges(Map& map){
    sort(map.edges.begin(), map.edges.end(),[](const Edge& a, const Edge& b){
        return a.from < b.from;
        });
    map.first.assign(map.points.size()+1, 0);
    for(const Edge& e : map.edges){
        ++map.first[e.from+1];
    }
    for(int v = 1; v < map.first.size(); ++v){
        map.first[v] += map.first[v-1];
    }
}

inline std::vector<bool> reachable(const Map& map, int start){
    std::vector<bool> seen(map.points.size(), false);
    std::vector<int> todo{start};
    seen[start] = true;
    while(!todo.empty()){
        const int v = todo.back();
        todo.pop_back();
        for(int e = map.first[v]; e < map.first[v+1]; ++e){
            const int w = map.edges[e].to;
            if(!seen[w]){
                seen[w] = true;
                todo.push_back(w);
            }
        }
    }
    return seen;
}

inline std::vector<bool> largest_connected_part(const Map& map){
    Map reversed = map;
    for(Edge& e : reversed.edges){
        std::swap(e.from, e.to);
    }
    index_edges(reversed);
    const int n = map.points.size();
    std::vector<bool> best;
    int best_size = 0;
    for(int seed = 0;(seed<n)&&(best_size<=n/2); seed += n/32+1){
        int start = (seed+n/2)%n;  
        std::vector<bool> part = reachable(map, start);
        const std::vector<bool> back = reachable(reversed, start);
        int size = 0;
        for(int v = 0; v < n; ++v){
            part[v] = part[v]&&back[v];
            size += part[v];
        }
        if(size > best_size){
            best = std::move(part);
            best_size = size;
        }
    }
    return best;
}

inline Map load_map(const std::string& path){
    std::vector<Road> roads = read_roads(path);
    if(roads.empty()){
        throw std::runtime_error("no roads found in " + path);
    }
    NodeData nodes = read_nodes(path, roads);
    const std::vector<Location>& places = nodes.places;
    if(places.empty()){
        throw std::runtime_error("no road nodes found in " + path);
    }

    Map all;
    all.points.resize(places.size());
    for(const Road& road : roads){
        for(int k = 0; k+1<road.nodes.size(); k++){
            int a = nodes.index[road.nodes[k]];
            int b = nodes.index[road.nodes[k+1]];
            if((a==b)||(a<0)||(b<0)) continue;
            float length = float(places[a].distance_to(places[b]));
            if(length <= 0.0f) continue;
            if(road.direction >= 0) all.edges.push_back({a, b, length, road.type});
            if(road.direction <= 0) all.edges.push_back({b, a, length, road.type});
        }
    }
    index_edges(all);
    std::vector<bool> keep = largest_connected_part(all);
    std::vector<int> renumbered(places.size(), 0);
    std::vector<Location> kept;
    for(int v = 0; v < places.size(); v++) {
        if(!keep[v]) continue;
        renumbered[v] = int(kept.size());
        kept.push_back(places[v]);
    }

    Map map;
    map.latitude = kept.front().lat;
    map.origin_x = std::numeric_limits<double>::max();
    map.origin_y = std::numeric_limits<double>::lowest();
    for(const Location& place : kept){
        Position p = place.mercator();
        map.origin_x = std::min(map.origin_x, p.x);
        map.origin_y = std::max(map.origin_y, p.y);
        map.north_latitude = std::max(map.north_latitude, place.lat);
    }
    for(const Location& place : kept){
        map.points.push_back(place.to_point(map));
    }
    for(const Edge& e : all.edges){
        if(keep[e.from]&&keep[e.to]){
            map.edges.push_back({renumbered[e.from], renumbered[e.to], e.length, e.road});
        }
    }
    index_edges(map);
    if(nodes.city){
        map.city = nodes.city->to_point(map);
    }
    return map;
}

// origin 0, 0
inline Point map_size(const Map& map){
    Point size;
    for(const Point& p : map.points){
        size = {std::max(size.x, p.x), std::max(size.y, p.y)};
    }
    return size;
}


inline Point map_centre(const Map& map){
    if(map.city) return *map.city; // not pointer, asks from optional
    const Point size = map_size(map);
    return {size.x/2, size.y/2};
}

// A*

struct Search{
    std::vector<int> explored;  
    std::vector<int> route;     
    float length = 0.0f;        
};

inline Search find_route(const Map& map, int source, int target){
    int n = map.points.size();
    float shrink = float(std::cos(radians(map.north_latitude)));
    std::vector<float> best(n, std::numeric_limits<float>::infinity());  
    std::vector<int> previous(n, -1);                                     
    std::vector<bool> done(n, false);                                     
    std::priority_queue<std::pair<float, int>, std::vector<std::pair<float, int>>, std::greater<>> queue;
    best[source] = 0.0f;
    queue.push({map.points[source].distance_to(map.points[target]) * shrink, source});
    Search search;
    while(!queue.empty()){
        int v = queue.top().second;
        queue.pop();
        if(done[v]) continue; 
        done[v] = true;
        if(v == target){
            search.length = best[v];
            for(int at = target; at != -1; at = previous[at]){
                search.route.push_back(at);
            }
            std::reverse(search.route.begin(), search.route.end());  
            break;
        }
        for(int e = map.first[v]; e < map.first[v+1]; e++){
            search.explored.push_back(e);
            int w = map.edges[e].to;
            float length = best[v]+map.edges[e].length;
            if(length >= best[w]) continue; 
            best[w] = length;
            previous[w] = v;
            if(!done[w]){
                float rest = map.points[w].distance_to(map.points[target]) * shrink;
                queue.push({length + rest, w});
            }
        }
    }
    return search;
}
