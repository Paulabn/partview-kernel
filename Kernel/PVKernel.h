// PVKernel: the only interface between the app and OpenCascade.
//
// The framework that implements this header contains OpenCascade Technology
// (LGPL 2.1 with the Open CASCADE exception). The app links to it dynamically
// and sees nothing but these plain C declarations.
//
// This file is published under the same terms as the library.
#ifndef PVKERNEL_H
#define PVKERNEL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define PVK_EXPORT __attribute__((visibility("default")))

typedef struct pvk_doc pvk_doc;

typedef enum {
    PVK_OK = 0,
    PVK_ERR_READ = 1,      // file missing, unreadable or not valid STEP / IGES
    PVK_ERR_TRANSFER = 2,  // parsed, but no geometry could be built
    PVK_ERR_EXCEPTION = 3, // the kernel threw; message in pvk_last_error()
    PVK_ERR_CANCELLED = 4, // the progress function asked to stop
} pvk_status;

// Told how far the work is, a few times a second, from whichever thread is
// doing it (never from two at once). `stage`: 0 parsing the file (no fraction
// is known, it is always 0), 1 building exact geometry, 2 tessellating.
// `fraction` runs from 0 to 1 within the stage, as OpenCascade counts it:
// for stage 1 that is by the file's structure, not by time (measured on a
// 20 MB assembly: it stays below 0.03 for the whole stage and then jumps to
// 1), so it is no use for a progress bar. Stage 1 is told twice: by pvk_open
// while the bodies are built, and by pvk_tessellate while the bodies of its
// batch are repaired (most of the work on a large STEP file; the fraction then
// counts repaired bodies). Return non-zero to stop the work; the call that was
// running then returns PVK_ERR_CANCELLED.
typedef int (*pvk_progress)(int stage, double fraction, void *context);

typedef struct {
    double read_seconds;     // parsing the file
    double transfer_seconds; // building exact geometry (B-Rep) and the product tree, without repairing it
    int32_t root_count;      // free shapes in the document
    int32_t solid_count;     // unique solids
    int32_t face_count;      // unique faces
    int32_t instance_count;  // leaf part instances in the assembly tree
    double bbox_min[3];
    double bbox_max[3];
} pvk_doc_info;

// One place in the assembly's tree: a sub-assembly, or a part where it stands
// (the same part placed twice is two of these). In the order of the file, a
// sub-assembly before what it holds.
typedef struct {
    int32_t parent;   // the place it belongs to, by number; -1 at the top
    int32_t is_part;  // 1: a part, with surfaces; 0: a sub-assembly
    const char *name; // as the file names it, UTF-8, may be empty; lives as long as the document
} pvk_node;

// The triangles of one part in a mesh: `index_count` indices from `first_index` on.
typedef struct {
    int32_t node; // which place of the tree (see pvk_tree)
    uint32_t first_index;
    uint32_t index_count;
} pvk_range;

// One flat triangle soup for the parts handed over by one call, already
// placed in assembly coordinates. Vertices are interleaved: position (3 floats), normal
// (3 floats, of the exact surface; all zero where none could be worked out), colour (4 bytes RGBA, as the screen takes them; alpha 0 where
// the file gives the part no colour) = 28 bytes.
typedef struct {
    void *vertices;
    uint32_t *indices;
    uint32_t vertex_count;
    uint32_t index_count;
    uint32_t triangle_count;
    uint32_t face_instance_count;
    uint32_t faces_without_mesh; // faces the tessellator could not triangulate, in the whole document (last piece only)
    pvk_range *ranges;           // which triangles are which part's: every triangle is in one range
    uint32_t range_count;
    double mesh_seconds;         // waiting for the parts of this piece (repair and tessellation)
    double extract_seconds;      // normals + copying into the buffers
} pvk_mesh;

#define PVK_VERTEX_STRIDE 28

PVK_EXPORT const char *pvk_version(void);
PVK_EXPORT const char *pvk_last_error(void);

// Reads a STEP (.step / .stp) or IGES (.igs / .iges) file, chosen by extension.
// `progress` may be NULL.
PVK_EXPORT pvk_status pvk_open(const char *path, pvk_progress progress, void *context,
                               pvk_doc **out_doc, pvk_doc_info *out_info);

// Makes the document's parts ready to draw and hands over the triangles of
// those that became ready since the last call, so that the app can draw the
// first parts while the rest are still being made. The first call starts the
// making of every part on all cores, the largest first: each part's bodies
// are repaired (the bodies of a STEP file are not repaired by pvk_open) and
// then tessellated. A call returns when parts with at least `face_budget`
// faces are ready, or when everything is; with 0 it waits for everything and
// returns it in one piece. `*out_done` becomes 1 with the last piece. The
// order in which parts come is by size and by chance, not the file's.
// `relative_deflection` is the allowed chord error as a fraction of the
// model's bounding-box diagonal; `angular_deflection` is in radians; both are
// taken from the first call. `progress` may be NULL; stopped through it, the
// call returns PVK_ERR_CANCELLED and the document can only be closed.
PVK_EXPORT pvk_status pvk_tessellate(pvk_doc *doc, double relative_deflection,
                                     double angular_deflection, uint32_t face_budget,
                                     pvk_progress progress, void *context,
                                     pvk_mesh *out_mesh, int *out_done);

// The assembly's tree as the file has it: `*out_count` places. Known as soon
// as the document is open. Lives as long as the document.
PVK_EXPORT const pvk_node *pvk_tree(const pvk_doc *doc, int32_t *out_count);

PVK_EXPORT void pvk_mesh_free(pvk_mesh *mesh);
PVK_EXPORT void pvk_close(pvk_doc *doc);

#ifdef __cplusplus
}
#endif

#endif
