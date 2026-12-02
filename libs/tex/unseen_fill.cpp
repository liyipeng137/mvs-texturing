#include "unseen_fill.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <iostream>
#include <limits>
#include <numeric>
#include <queue>
#include <unordered_map>

TEX_NAMESPACE_BEGIN
namespace {

using Color = math::Vec3f;
using EdgeKey = std::uint64_t;
using QueueItem = std::pair<float, int>;

EdgeKey edge_key(unsigned int a, unsigned int b) {
    return (EdgeKey(std::min(a,b)) << 32) | std::max(a,b);
}

float clamp_unit(float x) { return std::max(0.0f, std::min(1.0f, x)); }

Color linear_rgb(Color rgb) {
    for (int c = 0; c < 3; ++c) {
        float x = clamp_unit(rgb[c] / 255.0f);
        rgb[c] = x <= 0.04045f ? x / 12.92f : std::pow((x + 0.055f) / 1.055f, 2.4f);
    }
    return rgb;
}

Color display_rgb(Color rgb) {
    for (int c = 0; c < 3; ++c) {
        float x = clamp_unit(rgb[c]);
        rgb[c] = 255.0f * (x <= 0.0031308f ? 12.92f*x : 1.055f*std::pow(x, 1.0f/2.4f) - 0.055f);
    }
    return rgb;
}

// Smoothly fade to the component colour at a fixed distance along the mesh.
float influence(float distance, float width) {
    float x = clamp_unit(1.0f - distance / width);
    return x*x*(3.0f - 2.0f*x);
}

// Only corners joined across a two-face edge share a colour field. Two sheets
// touching at a single vertex, or meeting at a nonmanifold edge, stay separate.
int corner_root(std::vector<int> & parent, int i) {
    while (parent[i] != i) {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    return i;
}

struct Contact {
    int count = 0;
    int fill[2] = {-1,-1}; // Local face/corner packed as 3*f+k.
    int photo_corner = -1;
    std::size_t photo_face = 0;
};

struct Node {
    math::Vec3f position;
    Color color = Color(0.0f);
    float distance = std::numeric_limits<float>::infinity();
    int samples = 0;
    int component = -1;
    std::vector<int> neighbors;
};

struct FillFace {
    int node[3];
    int anchor[3] = {-1,-1,-1};
    float length[3];
    double area;
};

struct Anchor {
    int corner;
    int photo_corner;
    std::size_t photo_face;
    bool reverse;
    float length;
    std::vector<Color> colors;
};

struct Component {
    double area = 0.0;
    Color base;
    std::vector<int> anchors;
};

} // namespace

struct UnseenFill::Data {
    std::vector<int> by_face;
    std::vector<FillFace> faces;
    std::vector<Node> nodes;
    std::vector<Anchor> anchors;
    std::vector<Component> components;
    float width = 0.0f;
    Color fallback;
};

UnseenFill::~UnseenFill() = default;

UnseenFill::UnseenFill(mve::TriangleMesh::ConstPtr mesh, std::vector<std::size_t> const & fallback_face_ids,
    std::vector<unsigned char> const & is_photo_face, PhotoSampler const & sample_photo, Color const & fallback_rgb)
    : data(new Data) {
    auto & d = *data;
    d.fallback = fallback_rgb;
    auto const & indices = mesh->get_faces();
    auto const & vertices = mesh->get_vertices();
    d.by_face.assign(indices.size()/3, -1);
    if (fallback_face_ids.empty()) return;
    auto ids = fallback_face_ids;
    std::sort(ids.begin(), ids.end());
    d.faces.resize(ids.size());
    std::vector<int> parent(ids.size()*3);
    std::iota(parent.begin(), parent.end(), 0);

    std::unordered_map<EdgeKey, Contact> contacts;
    contacts.reserve(ids.size()*2);
    for (std::size_t f = 0; f < ids.size(); ++f) {
        d.by_face.at(ids[f]) = static_cast<int>(f);
        for (int k = 0; k < 3; ++k) {
            auto a = indices[3*ids[f]+k], b = indices[3*ids[f]+(k+1)%3];
            if (a != b) contacts.emplace(edge_key(a,b), Contact{});
            d.faces[f].length[k] = (vertices[b] - vertices[a]).norm();
        }
        auto v = &indices[3*ids[f]];
        d.faces[f].area = 0.5 * math::Vec3d(vertices[v[1]] - vertices[v[0]]).cross(
            math::Vec3d(vertices[v[2]] - vertices[v[0]])).norm();
    }
    for (std::size_t f = 0; f < d.by_face.size(); ++f) {
        for (int k = 0; k < 3; ++k) {
            auto a = indices[3*f+k], b = indices[3*f+(k+1)%3];
            auto found = contacts.find(edge_key(a,b));
            if (found == contacts.end()) continue;
            Contact & edge = found->second;
            ++edge.count;
            if (d.by_face[f] >= 0) {
                if (edge.fill[0] < 0) edge.fill[0] = 3*d.by_face[f]+k;
                else edge.fill[1] = 3*d.by_face[f]+k;
            } else if (is_photo_face.at(f)) {
                edge.photo_face = f;
                edge.photo_corner = k;
            }
        }
    }
    for (auto const & entry : contacts) {
        Contact const & edge = entry.second;
        if (edge.count != 2) continue;
        int a = edge.fill[0], b = edge.fill[1];
        if (a < 0) continue;
        int f = a/3, k = a%3;
        unsigned int va = indices[3*ids[f]+k];
        if (b >= 0) {
            int g = b/3, l = b%3;
            if (f == g) continue;
            bool reversed = va != indices[3*ids[g]+l];
            for (int t = 0; t < 2; ++t) {
                int u = corner_root(parent, 3*f+(k+t)%3);
                int v = corner_root(parent, 3*g+(l+(reversed ? 1-t : t))%3);
                parent[u] = v;
            }
        } else if (edge.photo_corner >= 0 && d.faces[f].length[k] > 0.0f) {
            d.faces[f].anchor[k] = static_cast<int>(d.anchors.size());
            d.anchors.push_back({a, edge.photo_corner, edge.photo_face,
                va != indices[3*edge.photo_face+edge.photo_corner], d.faces[f].length[k], {}});
        }
    }
    // Build a small intrinsic edge graph on just the failed regions.
    std::vector<int> root_to_node(parent.size(), -1);
    for (std::size_t f = 0; f < ids.size(); ++f) {
        auto & face = d.faces[f];
        for (int k = 0; k < 3; ++k) {
            int & id = root_to_node[corner_root(parent, static_cast<int>(3*f+k))];
            if (id < 0) {
                id = static_cast<int>(d.nodes.size());
                d.nodes.emplace_back();
                d.nodes.back().position = vertices[indices[3*ids[f]+k]];
            }
            face.node[k] = id;
        }
        for (int k = 0; k < 3; ++k) {
            int a = face.node[k], b = face.node[(k+1)%3];
            if (a == b) continue;
            d.nodes[a].neighbors.push_back(b);
            d.nodes[b].neighbors.push_back(a);
        }
    }
    for (auto & node : d.nodes) {
        auto & adj = node.neighbors;
        std::sort(adj.begin(), adj.end());
        adj.erase(std::unique(adj.begin(), adj.end()), adj.end());
    }
    std::vector<int> visit;
    for (std::size_t i = 0; i < d.nodes.size(); ++i) {
        if (d.nodes[i].component >= 0) continue;
        int component = static_cast<int>(d.components.size());
        d.components.emplace_back();
        d.nodes[i].component = component;
        visit.assign(1, static_cast<int>(i));
        for (std::size_t j = 0; j < visit.size(); ++j) {
            for (int next : d.nodes[visit[j]].neighbors) {
                if (d.nodes[next].component >= 0) continue;
                d.nodes[next].component = component;
                visit.push_back(next);
            }
        }
    }
    for (FillFace const & face : d.faces)
        d.components[d.nodes[face.node[0]].component].area += face.area;

    // The median seam-edge length gives a scale in mesh units without letting
    // long exterior triangles determine how far photograph detail propagates.
    std::vector<float> lengths;
    for (auto const & anchor : d.anchors) lengths.push_back(anchor.length);
    if (!lengths.empty()) {
        auto mid = lengths.begin() + lengths.size()/2;
        std::nth_element(lengths.begin(), mid, lengths.end());
        d.width = 4.0f * *mid;
    }
    for (std::size_t i = 0; i < d.anchors.size(); ++i) {
        Anchor & anchor = d.anchors[i];
        auto & face = d.faces[anchor.corner/3];
        int k = anchor.corner%3, l = anchor.photo_corner;
        auto & start = d.nodes[face.node[k]], &end = d.nodes[face.node[(k+1)%3]];
        // Sixteen intervals on a median-length boundary edge capture colour
        // changes along the seam while the large interior stays low-frequency.
        int segments = static_cast<int>(std::min(256.0f, std::max(2.0f, std::ceil(64*anchor.length/d.width))));
        for (int j = 0; j <= segments; ++j) {
            float t = static_cast<float>(j)/segments;
            if (anchor.reverse) t = 1.0f-t;
            math::Vec3f bary(0.0f);
            bary[l] = 1.0f-t; bary[(l+1)%3] = t;
            anchor.colors.push_back(linear_rgb(sample_photo(anchor.photo_face, bary)));
        }
        start.color += anchor.colors.front(); ++start.samples;
        end.color += anchor.colors.back(); ++end.samples;
        d.components[start.component].anchors.push_back(static_cast<int>(i));
    }

    std::size_t anchored_faces = 0, anchored_components = 0;
    for (auto & component : d.components) {
        component.base = linear_rgb(fallback_rgb);
        if (component.anchors.empty()) continue;
        ++anchored_components;
        // A length-weighted median prevents a few high-contrast edge samples
        // from tinting the entire region. Bin in display space for dark colours.
        std::array<std::array<double, 256>, 3> histogram{};
        double weight = 0.0;
        for (int i : component.anchors) {
            auto const & anchor = d.anchors[i];
            auto const & colors = anchor.colors;
            for (std::size_t j = 0; j < colors.size(); ++j) {
                double w = anchor.length/(colors.size()-1);
                if (j == 0 || j+1 == colors.size()) w *= 0.5;
                Color rgb = display_rgb(colors[j]);
                for (int c = 0; c < 3; ++c)
                    histogram[c][static_cast<int>(rgb[c]+0.5f)] += w;
                weight += w;
            }
        }
        Color median;
        for (int c = 0; c < 3; ++c) {
            double sum = 0.0;
            for (int j = 0; j < 256; ++j) {
                sum += histogram[c][j];
                if (sum >= 0.5*weight || j == 255) { median[c] = static_cast<float>(j); break; }
            }
        }
        component.base = linear_rgb(median);
    }
    for (auto const & face : d.faces)
        if (!d.components[d.nodes[face.node[0]].component].anchors.empty()) ++anchored_faces;

    // Extend colours along mesh edges in increasing surface distance. A node
    // with several routes towards the seam mixes their boundary colours.
    std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> queue;
    for (std::size_t i = 0; i < d.nodes.size(); ++i) {
        auto & node = d.nodes[i];
        if (!node.samples) continue;
        node.color /= static_cast<float>(node.samples);
        node.distance = 0.0f;
        queue.emplace(0.0f, static_cast<int>(i));
    }
    while (!queue.empty()) {
        QueueItem top = queue.top();
        queue.pop();
        Node & node = d.nodes[top.second];
        if (top.first != node.distance) continue;
        float sum = 0.0f;
        for (int id : node.neighbors) {
            Node & next = d.nodes[id];
            float length = (next.position - node.position).norm();
            float dist = node.distance + length;
            if (dist < next.distance && dist < d.width) {
                next.distance = dist;
                queue.emplace(dist, id);
            }
            if (!node.samples && next.distance < node.distance && length > 0.0f) {
                float w = (node.distance-next.distance)/length;
                node.color += w*next.color;
                sum += w;
            }
        }
        if (sum > 0.0f) node.color /= sum;
    }
    for (auto & anchor : d.anchors) {
        auto const & face = d.faces[anchor.corner/3];
        int k = anchor.corner%3;
        anchor.colors.front() = d.nodes[face.node[k]].color;
        anchor.colors.back() = d.nodes[face.node[(k+1)%3]].color;
    }
    std::cout << "\tSurface fill: " << anchored_faces << " photo-anchored faces in "
              << anchored_components << " components; " << d.faces.size()-anchored_faces
              << " faces in " << d.components.size()-anchored_components << " unanchored components; "
              << d.anchors.size() << " observed boundary edges; transition width " << d.width
              << " mesh units (4 median boundary-edge lengths)." << std::endl;
}

bool UnseenFill::use_low_density(std::size_t face_id, float density) const {
    int id = data->by_face.at(face_id);
    if (id < 0) return false;
    Component const & component = data->components[data->nodes[data->faces[id].node[0]].component];
    // A new island pays at least one texel plus the current two-pixel gutter
    // and bilinear footprint on both sides. Keep inexpensive anchored gaps.
    return component.anchors.empty() || !(density > 0.0f) || component.area*density*density > 49.0;
}

Color UnseenFill::sample(std::size_t face_id, math::Vec3f const & bary) const {
    Data const & d = *data;
    FillFace const & face = d.faces.at(d.by_face.at(face_id));
    Component const & component = d.components[d.nodes[face.node[0]].component];
    if (component.anchors.empty()) return d.fallback;
    Color const & base = component.base;
    auto const & nodes = d.nodes;
    math::Vec3f p(0.0f);
    for (int k = 0; k < 3; ++k) p += bary[k]*nodes[face.node[k]].position;
    Color sum(0.0f);
    float total = 0.0f;
    // Match the common edge trace from either incident face; interpolation
    // into the interior decays with physical distance, even for giant faces.
    for (int k = 0; k < 3; ++k) {
        Node const & a = nodes[face.node[k]], &b = nodes[face.node[(k+1)%3]];
        float length = face.length[k];
        if (!(length > 0.0f)) continue;
        math::Vec3f ab = b.position-a.position;
        float t = clamp_unit((p-a.position).dot(ab)/(length*length));
        float dist = (p-(a.position+t*ab)).norm();
        Color delta(0.0f);
        if (dist < d.width) {
            if (face.anchor[k] >= 0) {
                auto const & colors = d.anchors[face.anchor[k]].colors;
                float index = t*(colors.size()-1);
                auto lo = static_cast<std::size_t>(index);
                auto hi = std::min(lo+1, colors.size()-1);
                delta = (1-(index-lo))*colors[lo] + (index-lo)*colors[hi] - base;
            } else {
                delta = (1-t)*influence(a.distance+t*length, d.width)*(a.color-base)
                      + t*influence(b.distance+(1-t)*length, d.width)*(b.color-base);
            }
        }
        if (dist <= 1e-6f*d.width) return display_rgb(base+delta);
        // Normalize by the transition width to keep the weights unitless.
        float relative = dist/d.width;
        float weight = 1.0f/(relative*relative);
        sum += weight*influence(dist, d.width)*delta;
        total += weight;
    }
    return display_rgb(total > 0.0f ? base + sum/total : base);
}

TEX_NAMESPACE_END
