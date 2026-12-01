// Host-side smoke test: runs the same two-pass load the phone app runs and
// prints one line per file. Build and run through run-mac.sh.
#include "PVKernel.h"

#include <mach/mach.h>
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
    pvk_mesh first, fine;
    int done = 0;
    const unsigned budget = info.face_count / 8 > 1500 ? info.face_count / 8 : 1500;
    status = pvk_tessellate(doc, 0.001, getenv("PVK_ANGLE") ? atof(getenv("PVK_ANGLE")) : 0.35, budget, NULL, NULL, &first, &done);
    const double tFirst = now() - t0;
    if (status != PVK_OK) {
        printf("%-28s FAILED first batch: %s\n", name, pvk_last_error());
        return 1;
    }
    const pvk_mesh firstCopy = first;
    fine = first; // a small file is whole after the first batch
    if (!done) {
        pvk_mesh_free(&first);
        status = pvk_tessellate(doc, 0.001, getenv("PVK_ANGLE") ? atof(getenv("PVK_ANGLE")) : 0.35, 0, NULL, NULL, &fine, &done);
        if (status != PVK_OK) {
            printf("%-28s FAILED full mesh: %s\n", name, pvk_last_error());
            return 1;
        }
    }
    const double tFine = now() - t0;
    fprintf(stderr, "  after full mesh: now %.0f MB, peak %.0f MB\n", cur_mb(), peak_mb());
    {   // What was made, in a few numbers that must not change when only the way of making it does.
        unsigned long long colours = 1469598103934665603ULL;
        unsigned histogram[64] = {0};
        const unsigned char *v = (const unsigned char *)fine.vertices;
        for (unsigned i = 0; i < fine.vertex_count; ++i) {
            unsigned c;
            memcpy(&c, v + (size_t)i * PVK_VERTEX_STRIDE + 24, 4);
            histogram[(c * 2654435761u) >> 26]++;
        }
        for (int i = 0; i < 64; ++i) colours = (colours ^ histogram[i]) * 1099511628211ULL;
        printf("%-28s box %.3f %.3f %.3f .. %.3f %.3f %.3f | diagonal %.4f | face instances %u | vertices %u | colours %016llx\n", name,
               info.bbox_min[0], info.bbox_min[1], info.bbox_min[2], info.bbox_max[0], info.bbox_max[1], info.bbox_max[2],
               sqrt((info.bbox_max[0] - info.bbox_min[0]) * (info.bbox_max[0] - info.bbox_min[0]) + (info.bbox_max[1] - info.bbox_min[1]) * (info.bbox_max[1] - info.bbox_min[1]) + (info.bbox_max[2] - info.bbox_min[2]) * (info.bbox_max[2] - info.bbox_min[2])),
               fine.face_instance_count, fine.vertex_count, colours);
    }
    printf("%-28s read %5.2f  build %5.2f | first batch %7u tris at %5.2fs | all %8u tris at %5.2fs "
           "(mesh %4.2f+%4.2f, %u faces no mesh) | solids %d faces %d inst %d | peak %5.0f MB\n",
           name, info.read_seconds, info.transfer_seconds, firstCopy.triangle_count, tFirst,
           fine.triangle_count, tFine, fine.mesh_seconds, fine.extract_seconds, fine.faces_without_mesh,
           info.solid_count, info.face_count, info.instance_count, peak_mb());
    if (getenv("PVK_PAUSE")) { fprintf(stderr, "paused pid %d\n", getpid()); sleep(atoi(getenv("PVK_PAUSE"))); }
    pvk_close(doc);
    fprintf(stderr, "  after close (mesh buffers only): now %.0f MB\n", cur_mb());
    pvk_mesh_free(&fine);
    return 0;
}
