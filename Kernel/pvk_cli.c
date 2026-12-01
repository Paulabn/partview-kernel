// Host-side smoke test: runs the same two-pass load the phone app runs and
// prints one line per file. Build and run through run-mac.sh.
#include "PVKernel.h"

#include <mach/mach.h>
#include <malloc/malloc.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <string.h>
#include <time.h>

static double now(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static double cur_mb(void) {
    task_vm_info_data_t info;
    mach_msg_type_number_t count = TASK_VM_INFO_COUNT;
    if (task_info(mach_task_self(), TASK_VM_INFO, (task_info_t)&info, &count) != KERN_SUCCESS) return 0;
    return info.phys_footprint / 1048576.0;
}

static double peak_mb(void) {
    task_vm_info_data_t info;
    mach_msg_type_number_t count = TASK_VM_INFO_COUNT;
    if (task_info(mach_task_self(), TASK_VM_INFO, (task_info_t)&info, &count) != KERN_SUCCESS) return 0;
    return info.ledger_phys_footprint_peak / 1048576.0;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: pvk_cli file.step\n");
        return 2;
    }
    const char *name = strrchr(argv[1], '/');
    name = name ? name + 1 : argv[1];
    const double t0 = now();
    pvk_doc *doc = NULL;
    pvk_doc_info info;
    pvk_status status = pvk_open(argv[1], NULL, NULL, &doc, &info);
    if (status != PVK_OK) {
        printf("%-28s FAILED open (%d): %s\n", name, status, pvk_last_error());
        return 1;
    }
    fprintf(stderr, "  after open: now %.0f MB, peak %.0f MB\n", cur_mb(), peak_mb());
    {   // The assembly's tree: how many places, how many of them parts; with PVK_TREE, each by name.
        int32_t count = 0;
        const pvk_node *tree = pvk_tree(doc, &count);
        int parts = 0;
        for (int i = 0; i < count; ++i) parts += tree[i].is_part;
        fprintf(stderr, "  tree: %d places, %d of them parts\n", count, parts);
        if (getenv("PVK_TREE")) {
            for (int i = 0; i < count; ++i) {
                int depth = 0;
                for (int up = tree[i].parent; up >= 0; up = tree[up].parent) ++depth;
                fprintf(stderr, "  %*s%s %s\n", depth * 2, "", tree[i].is_part ? "-" : "+", tree[i].name);
            }
        }
    }
    // Piece by piece, as the app takes it; what was made is summed up in a few
    // numbers that must not change when only the way of making it does.
    const unsigned budget = getenv("PVK_BUDGET") ? (unsigned)atoi(getenv("PVK_BUDGET"))
                          : info.face_count / 8 > 1500 ? info.face_count / 8 : 1500;
    const double angle = getenv("PVK_ANGLE") ? atof(getenv("PVK_ANGLE")) : 0.35;
    unsigned histogram[64] = {0};
    unsigned triangles = 0, vertices = 0, instances = 0, missing = 0, pieces = 0, firstTriangles = 0, ranged = 0, unplaced = 0;
    double tFirst = 0;
    unsigned normalsOff = 0, normalsAgainst = 0, normalsNone = 0;
    int done = 0;
    while (!done) {
        pvk_mesh piece;
        status = pvk_tessellate(doc, 0.001, angle, budget, NULL, NULL, &piece, &done);
        if (status != PVK_OK) {
            printf("%-28s FAILED piece %u: %s\n", name, pieces + 1, pvk_last_error());
            return 1;
        }
        if (pieces++ == 0) {
            tFirst = now() - t0;
            firstTriangles = piece.triangle_count;
        }
        if (getenv("PVK_PIECES")) fprintf(stderr, "  piece %u at %.2f s: %u triangles, now %.0f MB, peak %.0f MB\n", pieces, now() - t0, piece.triangle_count, cur_mb(), peak_mb());
        const unsigned char *v = (const unsigned char *)piece.vertices;
        for (unsigned i = 0; i < piece.vertex_count; ++i) {
            unsigned c;
            memcpy(&c, v + (size_t)i * PVK_VERTEX_STRIDE + 24, 4);
            histogram[(c * 2654435761u) >> 26]++;
        }
        if (getenv("PVK_BOXES")) {
            // Where each part lies: parts in the same place show as boxes that are the same.
            int32_t count = 0;
            const pvk_node *tree = pvk_tree(doc, &count);
            for (unsigned r = 0; r < piece.range_count; ++r) {
                float low[3] = {1e30f, 1e30f, 1e30f}, high[3] = {-1e30f, -1e30f, -1e30f};
                for (unsigned i = 0; i < piece.ranges[r].index_count; ++i) {
                    float p[3];
                    memcpy(p, v + (size_t)piece.indices[piece.ranges[r].first_index + i] * PVK_VERTEX_STRIDE, 12);
                    for (int k = 0; k < 3; ++k) { if (p[k] < low[k]) low[k] = p[k]; if (p[k] > high[k]) high[k] = p[k]; }
                }
                int32_t node = piece.ranges[r].node;
                fprintf(stderr, "  BOX %8.2f %8.2f %8.2f .. %8.2f %8.2f %8.2f  %s\n", low[0], low[1], low[2], high[0], high[1], high[2],
                        node >= 0 && node < count ? tree[node].name : "?");
            }
        }
        if (getenv("PVK_NORMALS")) {
            // How well the surface directions agree with the triangles they belong to:
            // on a properly tessellated surface the two differ by less than the angle asked for.
            for (unsigned r = 0; r < piece.range_count; ++r) {
                unsigned off = 0, against = 0, none = 0, all = piece.ranges[r].index_count / 3;
                double offArea = 0, area = 0;
                for (unsigned t = 0; t < all; ++t) {
                    float p[3][3], d[3][3];
                    for (int k = 0; k < 3; ++k) {
                        unsigned index = piece.indices[piece.ranges[r].first_index + t * 3 + k];
                        memcpy(p[k], v + (size_t)index * PVK_VERTEX_STRIDE, 12);
                        memcpy(d[k], v + (size_t)index * PVK_VERTEX_STRIDE + 12, 12);
                    }
                    double a[3] = {p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]};
                    double b[3] = {p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]};
                    double n[3] = {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
                    double length = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                    if (length <= 0) continue;
                    area += length / 2;
                    int bad = 0;
                    for (int k = 0; k < 3; ++k) {
                        double size = sqrt(d[k][0] * d[k][0] + d[k][1] * d[k][1] + d[k][2] * d[k][2]);
                        if (size < 0.5) { bad |= 4; continue; }
                        double agree = (n[0] * d[k][0] + n[1] * d[k][1] + n[2] * d[k][2]) / length / size;
                        if (agree < -0.7) bad |= 2; else if (agree < 0.7) bad |= 1;
                    }
                    if (bad & 1) { ++off; offArea += length / 2; }
                    if (bad & 2) ++against;
                    if (bad & 4) ++none;
                }
                normalsOff += off; normalsAgainst += against; normalsNone += none;
                if (off || against || none) {
                    int32_t count = 0;
                    const pvk_node *tree = pvk_tree(doc, &count);
                    int32_t node = piece.ranges[r].node;
                    fprintf(stderr, "  NORMALS %-40s %u triangles: %u off by more than 45 degrees (%.0f%% of its area), %u the other way round, %u without\n",
                            node >= 0 && node < count ? tree[node].name : "?", all, off, area > 0 ? 100 * offArea / area : 0, against, none);
                }
            }
        }
        triangles += piece.triangle_count;
        vertices += piece.vertex_count;
        instances += piece.face_instance_count;
        missing = piece.faces_without_mesh;
        for (unsigned i = 0; i < piece.range_count; ++i) {
            ranged += piece.ranges[i].index_count / 3;
            if (piece.ranges[i].node < 0) ++unplaced;
        }
        pvk_mesh_free(&piece);
    }
    const double tAll = now() - t0;
    fprintf(stderr, "  after all pieces: now %.0f MB, peak %.0f MB\n", cur_mb(), peak_mb());
    malloc_zone_pressure_relief(NULL, 0);
    fprintf(stderr, "  after giving free memory back: now %.0f MB\n", cur_mb());
    if (getenv("PVK_NORMALS")) fprintf(stderr, "  NORMALS in all: %u triangles off by more than 45 degrees, %u the other way round, %u without, of %u\n", normalsOff, normalsAgainst, normalsNone, triangles);
    if (ranged != triangles || unplaced) fprintf(stderr, "  RANGES: %u of %u triangles are in a part's range, %u ranges without a place\n", ranged, triangles, unplaced);
    unsigned long long colours = 1469598103934665603ULL;
    for (int i = 0; i < 64; ++i) colours = (colours ^ histogram[i]) * 1099511628211ULL;
    printf("%-28s diagonal %.4f | face instances %u | vertices %u | colours %016llx\n", name,
           sqrt((info.bbox_max[0] - info.bbox_min[0]) * (info.bbox_max[0] - info.bbox_min[0]) + (info.bbox_max[1] - info.bbox_min[1]) * (info.bbox_max[1] - info.bbox_min[1]) + (info.bbox_max[2] - info.bbox_min[2]) * (info.bbox_max[2] - info.bbox_min[2])),
           instances, vertices, colours);
    printf("%-28s read %5.2f  build %5.2f | first piece %7u tris at %5.2fs | all %8u tris at %5.2fs in %u pieces "
           "(%u faces no mesh) | solids %d faces %d inst %d | peak %5.0f MB\n",
           name, info.read_seconds, info.transfer_seconds, firstTriangles, tFirst, triangles, tAll, pieces, missing,
           info.solid_count, info.face_count, info.instance_count, peak_mb());
    if (getenv("PVK_PAUSE")) { fprintf(stderr, "paused pid %d\n", getpid()); sleep(atoi(getenv("PVK_PAUSE"))); }
    pvk_close(doc);
    fprintf(stderr, "  after close (mesh buffers only): now %.0f MB\n", cur_mb());
    return 0;
}
