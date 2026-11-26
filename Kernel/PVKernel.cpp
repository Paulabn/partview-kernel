// PVKernel implementation: STEP / IGES -> exact geometry -> triangles.
//
// Published under the GNU Lesser General Public License, version 2.1, with
// the Open CASCADE exception, like the library it is linked with.
#include "PVKernel.h"

#include <BRepBndLib.hxx>
#include <BRepLib_ToolTriangulatedShape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Geom_Surface.hxx>
#ifndef PVK_NO_IGES
#include <IGESCAFControl_Reader.hxx>
#endif
#include <IMeshTools_Parameters.hxx>
#include <Message_ProgressIndicator.hxx>
#include <Message_ProgressScope.hxx>
#include <NCollection_DataMap.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <OSD_Parallel.hxx>
#include <Poly_Triangulation.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Version.hxx>
#include <NCollection_Sequence.hxx>
#include <TDF_Label.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFPrs.hxx>
#include <XCAFPrs_DocumentExplorer.hxx>
#include <XCAFPrs_Style.hxx>

#include <algorithm>
#include <atomic>
#include <mutex>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_set>
#include <vector>

namespace {

thread_local std::string gLastError;

double now() {
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

bool hasSuffix(const std::string &s, const char *suffix) {
    std::string lower(s);
    std::transform(lower.begin(), lower.end(), lower.begin(), ::tolower);
    const size_t n = std::strlen(suffix);
    return lower.size() >= n && lower.compare(lower.size() - n, n, suffix) == 0;
}

// Hands OpenCascade's own account of how far it is to the app, a few times a
// second, and tells OpenCascade to stop when the app says so.
class Progress : public Message_ProgressIndicator {
    DEFINE_STANDARD_RTTI_INLINE(Progress, Message_ProgressIndicator)
public:
    Progress(pvk_progress function, void *context, int stage)
        : myFunction(function), myContext(context), myStage(stage) {}

    bool Cancelled() const { return myCancelled.load(); }

    // For a stage OpenCascade gives no account of.
    void Tell(double fraction) {
        if (myFunction && myFunction(myStage, fraction, myContext)) myCancelled.store(true);
    }

protected:
    bool UserBreak() override { return myCancelled.load(); }

    void Show(const Message_ProgressScope &, const bool) override {
        if (!myFunction) return;
        // Tessellation reports from many threads: one at a time, the others skip.
        std::unique_lock<std::mutex> lock(myMutex, std::try_to_lock);
        if (!lock.owns_lock()) return;
        const double t = now();
        if (t - myLast < 0.05) return;
        myLast = t;
        if (myFunction(myStage, GetPosition(), myContext)) myCancelled.store(true);
    }

private:
    pvk_progress myFunction;
    void *myContext;
    int myStage;
    std::atomic<bool> myCancelled{false};
    std::mutex myMutex;
    double myLast = 0;
};

// How many faces go into one tessellator call (see pvk_tessellate).
const size_t kFacesPerMeshCall = 1000;

// A part with no colour in the file: alpha 0, which the app reads as "no
// colour of its own" and draws in the material the person chose. The grey is
// there for a viewer that ignores alpha. Memory order R,G,B,A.
const uint32_t kDefaultColor = 0x00B4B0AAu;

uint32_t packColor(const Quantity_ColorRGBA &c) {
    // Quantity_Color stores linear RGB; the app works with colours as the
    // screen takes them (sRGB), so convert here.
    NCollection_Vec4<float> srgb = Quantity_ColorRGBA::Convert_LinearRGB_To_sRGB(
        NCollection_Vec4<float>(c.GetRGB().Red(), c.GetRGB().Green(), c.GetRGB().Blue(), c.Alpha()));
    auto b = [](float v) { return (uint32_t)std::lround(std::min(1.0f, std::max(0.0f, v)) * 255.0f); };
    return b(srgb.r()) | (b(srgb.g()) << 8) | (b(srgb.b()) << 16) | (0xFFu << 24);
}

struct FaceInstance {
    TopoDS_Face face; // located inside its part
    gp_Trsf placement; // part instance -> assembly coordinates
    uint32_t color;
    uint32_t vertexOffset;
    uint32_t indexOffset;
};

typedef NCollection_IndexedDataMap<TopoDS_Shape, XCAFPrs_Style, TopTools_ShapeMapHasher> StyleMap;
typedef NCollection_DataMap<TopoDS_Shape, uint32_t, TopTools_ShapeMapHasher> FaceColorMap;

// Resolves the colour of every face of one part: the most specific style
// wins (face, then shell, solid, ... up to the part itself).
void collectFaceColors(const TDF_Label &label, const XCAFPrs_Style &inherited, FaceColorMap &out) {
    StyleMap styles;
    XCAFPrs::CollectStyleSettings(label, TopLoc_Location(), styles);
    for (int type = TopAbs_FACE; type >= TopAbs_COMPOUND; --type) {
        for (StyleMap::Iterator it(styles); it.More(); it.Next()) {
            const TopoDS_Shape &key = it.Key();
            if (key.ShapeType() != type) continue;
            const XCAFPrs_Style &style = it.Value();
            uint32_t color;
            if (style.IsSetColorSurf()) color = packColor(style.GetColorSurfRGBA());
            else if (inherited.IsSetColorSurf()) color = packColor(inherited.GetColorSurfRGBA());
            else continue;
            if (type == TopAbs_FACE) {
                out.Bind(key, color);
            } else {
                for (TopExp_Explorer ex(key, TopAbs_FACE); ex.More(); ex.Next()) {
                    if (!out.IsBound(ex.Current())) out.Bind(ex.Current(), color);
                }
            }
        }
    }
}

} // namespace

struct pvk_doc {
    occ::handle<TDocStd_Document> document;
    TopoDS_Compound all; // every free shape, for the bounding box and counts
    double diagonal = 0;
    // Unique parts in document order, and how many of them are tessellated.
    std::vector<TopoDS_Shape> parts;
    std::vector<uint32_t> partFaces;
    size_t nextPart = 0;
};

extern "C" {

const char *pvk_version(void) { return "OpenCascade " OCC_VERSION_COMPLETE; }

const char *pvk_last_error(void) { return gLastError.c_str(); }

pvk_status pvk_open(const char *path, pvk_progress progress, void *context,
                    pvk_doc **out_doc, pvk_doc_info *out_info) {
    *out_doc = nullptr;
    std::memset(out_info, 0, sizeof(*out_info));
    gLastError.clear();
    try {
        occ::handle<Progress> parsing = new Progress(progress, context, 0);
        occ::handle<Progress> building = new Progress(progress, context, 1);
        parsing->Tell(0);
        if (parsing->Cancelled()) return PVK_ERR_CANCELLED;
        occ::handle<TDocStd_Document> document = new TDocStd_Document("BinXCAF");
        const std::string file(path);
        const double t0 = now();
        double t1 = t0;
#ifndef PVK_NO_IGES
        if (hasSuffix(file, ".igs") || hasSuffix(file, ".iges")) {
            IGESCAFControl_Reader reader;
            reader.SetColorMode(true);
            reader.SetNameMode(true);
            reader.SetLayerMode(false);
            if (reader.ReadFile(path) != IFSelect_RetDone) {
                gLastError = "The file could not be read as IGES.";
                return PVK_ERR_READ;
            }
            t1 = now();
            const bool built = reader.Transfer(document, building->Start());
            if (building->Cancelled()) return PVK_ERR_CANCELLED;
            if (!built) {
                gLastError = "No geometry could be built from the file.";
                return PVK_ERR_TRANSFER;
            }
        } else
#endif
        {
            STEPCAFControl_Reader reader;
            reader.SetColorMode(true);
            reader.SetNameMode(true);
            reader.SetLayerMode(false);
            reader.SetPropsMode(false);
            reader.SetGDTMode(false);
            reader.SetMatMode(false);
            reader.SetViewMode(false);
            if (reader.ReadFile(path) != IFSelect_RetDone) {
                gLastError = "The file could not be read as STEP.";
                return PVK_ERR_READ;
            }
            t1 = now();
            const bool built = reader.Transfer(document, building->Start());
            if (building->Cancelled()) return PVK_ERR_CANCELLED;
            if (!built) {
                gLastError = "No geometry could be built from the file.";
                return PVK_ERR_TRANSFER;
            }
        }
        const double t2 = now();

        pvk_doc *doc = new pvk_doc;
        doc->document = document;
        occ::handle<XCAFDoc_ShapeTool> shapeTool = XCAFDoc_DocumentTool::ShapeTool(document->Main());
        NCollection_Sequence<TDF_Label> roots;
        shapeTool->GetFreeShapes(roots);
        BRep_Builder builder;
        builder.MakeCompound(doc->all);
        for (int i = 1; i <= roots.Length(); ++i) {
            TopoDS_Shape shape = shapeTool->GetShape(roots.Value(i));
            if (!shape.IsNull()) builder.Add(doc->all, shape);
        }

        Bnd_Box box;
        BRepBndLib::Add(doc->all, box, false);
        if (box.IsVoid()) {
            delete doc;
            gLastError = "The file contains no geometry.";
            return PVK_ERR_TRANSFER;
        }
        box.Get(out_info->bbox_min[0], out_info->bbox_min[1], out_info->bbox_min[2],
                out_info->bbox_max[0], out_info->bbox_max[1], out_info->bbox_max[2]);
        doc->diagonal = std::sqrt(box.SquareExtent());

        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> solids, faces;
        TopExp::MapShapes(doc->all, TopAbs_SOLID, solids);
        TopExp::MapShapes(doc->all, TopAbs_FACE, faces);
        std::unordered_set<const void *> uniqueSolids, uniqueFaces;
        for (int i = 1; i <= solids.Extent(); ++i) uniqueSolids.insert(solids(i).TShape().get());
        for (int i = 1; i <= faces.Extent(); ++i) uniqueFaces.insert(faces(i).TShape().get());

        int instances = 0;
        std::unordered_set<const void *> seenParts;
        for (XCAFPrs_DocumentExplorer ex(document, XCAFPrs_DocumentExplorerFlags_OnlyLeafNodes |
                                                       XCAFPrs_DocumentExplorerFlags_NoStyle);
             ex.More(); ex.Next()) {
            ++instances;
            TopoDS_Shape part = XCAFDoc_ShapeTool::GetShape(ex.Current().RefLabel);
            if (part.IsNull() || !seenParts.insert(part.TShape().get()).second) continue;
            uint32_t count = 0;
            for (TopExp_Explorer fx(part, TopAbs_FACE); fx.More(); fx.Next()) ++count;
            doc->parts.push_back(part);
            doc->partFaces.push_back(count);
        }

        out_info->read_seconds = t1 - t0;
        out_info->transfer_seconds = t2 - t1;
        out_info->root_count = roots.Length();
        out_info->solid_count = (int32_t)uniqueSolids.size();
        out_info->face_count = (int32_t)uniqueFaces.size();
        out_info->instance_count = instances;
        *out_doc = doc;
        return PVK_OK;
    } catch (const Standard_Failure &failure) {
        gLastError = failure.what() ? failure.what() : "kernel failure";
        return PVK_ERR_EXCEPTION;
    } catch (const std::exception &e) {
        gLastError = e.what();
        return PVK_ERR_EXCEPTION;
    } catch (...) {
        gLastError = "unknown failure";
        return PVK_ERR_EXCEPTION;
    }
}

pvk_status pvk_tessellate(pvk_doc *doc, double relative_deflection, double angular_deflection,
                          uint32_t face_budget, pvk_progress progress, void *context,
                          pvk_mesh *out_mesh, int *out_done) {
    std::memset(out_mesh, 0, sizeof(*out_mesh));
    gLastError.clear();
    try {
        occ::handle<Progress> meshing = new Progress(progress, context, 2);
        const double t0 = now();
        // The next batch of parts: at least one, then until the face budget is used.
        TopoDS_Compound batch;
        BRep_Builder builder;
        builder.MakeCompound(batch);
        uint32_t batchFaces = 0;
        while (doc->nextPart < doc->parts.size() &&
               (face_budget == 0 || batchFaces == 0 || batchFaces < face_budget)) {
            builder.Add(batch, doc->parts[doc->nextPart]);
            batchFaces += doc->partFaces[doc->nextPart];
            ++doc->nextPart;
        }
        const bool done = doc->nextPart >= doc->parts.size();
        if (out_done) *out_done = done ? 1 : 0;
        IMeshTools_Parameters params;
        params.Deflection = std::max(doc->diagonal * relative_deflection, 1e-6);
        params.Angle = angular_deflection;
        params.Relative = false;
        params.InParallel = true;
        if (batchFaces > 0) {
            // The tessellator keeps about 110 KB of working memory per face
            // until its call returns, so one call over a 25,000-face assembly
            // peaks near 3 GB. Feeding it a limited number of faces at a time
            // bounds that; faces inside a chunk are still meshed in parallel.
            size_t chunkFaces = kFacesPerMeshCall;
            if (const char *env = std::getenv("PVK_CHUNK")) chunkFaces = (size_t)std::atol(env);
            if (chunkFaces == 0) {
                BRepMesh_IncrementalMesh mesher(batch, params, meshing->Start());
            } else {
                NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> faces;
                TopExp::MapShapes(batch, TopAbs_FACE, faces);
                Message_ProgressScope whole(meshing->Start(), "faces", faces.Extent());
                for (int first = 1; first <= faces.Extent() && whole.More(); first += (int)chunkFaces) {
                    TopoDS_Compound chunk;
                    builder.MakeCompound(chunk);
                    const int last = std::min(faces.Extent(), first + (int)chunkFaces - 1);
                    for (int i = first; i <= last; ++i) builder.Add(chunk, faces(i));
                    BRepMesh_IncrementalMesh mesher(chunk, params, whole.Next(last - first + 1));
                }
            }
            if (meshing->Cancelled()) {
                // Parts are taken again from the start by a later call.
                doc->nextPart = 0;
                return PVK_ERR_CANCELLED;
            }
        }
        const double t1 = now();

        // Pass 1: list every face of every part instance, with its colour.
        std::vector<FaceInstance> items;
        std::vector<TopoDS_Face> uniqueFaces;
        std::unordered_set<const void *> seen;
        uint32_t vertexCount = 0, indexCount = 0, missing = 0;
        for (XCAFPrs_DocumentExplorer ex(doc->document, XCAFPrs_DocumentExplorerFlags_OnlyLeafNodes);
             ex.More(); ex.Next()) {
            const XCAFPrs_DocumentNode &node = ex.Current();
            if (!node.Style.IsVisible()) continue;
            TopoDS_Shape part = XCAFDoc_ShapeTool::GetShape(node.RefLabel);
            if (part.IsNull()) continue;
            FaceColorMap colors;
            collectFaceColors(node.RefLabel, node.Style, colors);
            const uint32_t partColor =
                node.Style.IsSetColorSurf() ? packColor(node.Style.GetColorSurfRGBA()) : kDefaultColor;
            const gp_Trsf placement = node.Location.Transformation();
            for (TopExp_Explorer fx(part, TopAbs_FACE); fx.More(); fx.Next()) {
                const TopoDS_Face &face = TopoDS::Face(fx.Current());
                TopLoc_Location loc;
                const occ::handle<Poly_Triangulation> &tri = BRep_Tool::Triangulation(face, loc);
                if (tri.IsNull() || tri->NbTriangles() == 0) {
                    ++missing;
                    if (done && std::getenv("PVK_DEBUG")) {
                        Bnd_Box fb;
                        BRepBndLib::Add(face, fb, false);
                        occ::handle<Geom_Surface> surf = BRep_Tool::Surface(face);
                        int wires = 0, edges = 0;
                        for (TopExp_Explorer wx(face, TopAbs_WIRE); wx.More(); wx.Next()) ++wires;
                        for (TopExp_Explorer exx(face, TopAbs_EDGE); exx.More(); exx.Next()) ++edges;
                        std::fprintf(stderr, "  no mesh: %s extent %.4g (model %.4g) wires %d edges %d\n",
                                     surf.IsNull() ? "null surface" : surf->DynamicType()->Name(),
                                     fb.IsVoid() ? -1.0 : std::sqrt(fb.SquareExtent()), doc->diagonal, wires, edges);
                    }
                    continue;
                }
                FaceInstance item;
                item.face = face;
                item.placement = placement;
                item.color = partColor;
                colors.Find(face, item.color);
                item.vertexOffset = vertexCount;
                item.indexOffset = indexCount;
                vertexCount += (uint32_t)tri->NbNodes();
                indexCount += (uint32_t)tri->NbTriangles() * 3;
                items.push_back(item);
                if (seen.insert(tri.get()).second) uniqueFaces.push_back(face);
            }
        }

        // Exact surface normals, once per unique face.
        OSD_Parallel::For(0, (int)uniqueFaces.size(), [&](int i) {
            TopLoc_Location loc;
            const occ::handle<Poly_Triangulation> &tri = BRep_Tool::Triangulation(uniqueFaces[i], loc);
            BRepLib_ToolTriangulatedShape::ComputeNormals(uniqueFaces[i], tri);
        });

        // Pass 2: fill the buffers.
        uint8_t *vertices = (uint8_t *)std::malloc((size_t)std::max(vertexCount, 1u) * PVK_VERTEX_STRIDE);
        uint32_t *indices = (uint32_t *)std::malloc((size_t)std::max(indexCount, 1u) * sizeof(uint32_t));
        if (!vertices || !indices) {
            std::free(vertices);
            std::free(indices);
            gLastError = "Not enough memory for the mesh.";
            return PVK_ERR_EXCEPTION;
        }
        OSD_Parallel::For(0, (int)items.size(), [&](int i) {
            const FaceInstance &item = items[i];
            TopLoc_Location loc;
            const occ::handle<Poly_Triangulation> &tri = BRep_Tool::Triangulation(item.face, loc);
            const gp_Trsf trsf = item.placement * loc.Transformation();
            const bool reversed = (item.face.Orientation() == TopAbs_REVERSED) != trsf.IsNegative();
            const bool flipNormal = item.face.Orientation() == TopAbs_REVERSED;
            const bool hasNormals = tri->HasNormals();
            uint8_t *v = vertices + (size_t)item.vertexOffset * PVK_VERTEX_STRIDE;
            for (int n = 1; n <= tri->NbNodes(); ++n, v += PVK_VERTEX_STRIDE) {
                gp_Pnt p = tri->Node(n).Transformed(trsf);
                float pos[3] = {(float)p.X(), (float)p.Y(), (float)p.Z()};
                float nrm[3] = {0, 0, 0}; // none known: the app works one out from the triangles
                if (hasNormals) {
                    gp_Dir d = tri->Normal(n);
                    gp_Vec vec(d);
                    vec.Transform(trsf);
                    if (flipNormal) vec.Reverse();
                    const double len = vec.Magnitude();
                    if (len > 1e-12) {
                        nrm[0] = (float)(vec.X() / len);
                        nrm[1] = (float)(vec.Y() / len);
                        nrm[2] = (float)(vec.Z() / len);
                    }
                }
                std::memcpy(v, pos, 12);
                std::memcpy(v + 12, nrm, 12);
                std::memcpy(v + 24, &item.color, 4);
            }
            uint32_t *out = indices + item.indexOffset;
            for (int t = 1; t <= tri->NbTriangles(); ++t, out += 3) {
                int a, b, c;
                tri->Triangle(t).Get(a, b, c);
                if (reversed) std::swap(b, c);
                out[0] = item.vertexOffset + (uint32_t)(a - 1);
                out[1] = item.vertexOffset + (uint32_t)(b - 1);
                out[2] = item.vertexOffset + (uint32_t)(c - 1);
            }
        });
        const double t2 = now();

        out_mesh->vertices = vertices;
        out_mesh->indices = indices;
        out_mesh->vertex_count = vertexCount;
        out_mesh->index_count = indexCount;
        out_mesh->triangle_count = indexCount / 3;
        out_mesh->face_instance_count = (uint32_t)items.size();
        out_mesh->faces_without_mesh = done ? missing : 0;
        out_mesh->mesh_seconds = t1 - t0;
        out_mesh->extract_seconds = t2 - t1;
        return PVK_OK;
    } catch (const Standard_Failure &failure) {
        gLastError = failure.what() ? failure.what() : "kernel failure";
        return PVK_ERR_EXCEPTION;
    } catch (const std::exception &e) {
        gLastError = e.what();
        return PVK_ERR_EXCEPTION;
    } catch (...) {
        gLastError = "unknown failure";
        return PVK_ERR_EXCEPTION;
    }
}

void pvk_mesh_free(pvk_mesh *mesh) {
    std::free(mesh->vertices);
    std::free(mesh->indices);
    std::memset(mesh, 0, sizeof(*mesh));
}

void pvk_close(pvk_doc *doc) { delete doc; }

} // extern "C"
