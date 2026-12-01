// PVKernel implementation: STEP / IGES -> exact geometry -> triangles.
//
// Published under the GNU Lesser General Public License, version 2.1, with
// the Open CASCADE exception, like the library it is linked with.
#include "PVKernel.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBndLib.hxx>
#include <BRepLib_ToolTriangulatedShape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BndLib_Add3dCurve.hxx>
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
#include <Resource_Manager.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <ShapeProcess.hxx>
#include <ShapeProcess_Operator.hxx>
#include <ShapeProcess_ShapeContext.hxx>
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
#include <TopoDS_Edge.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFPrs.hxx>
#include <XCAFPrs_DocumentExplorer.hxx>
#include <XCAFPrs_Style.hxx>
#include <XSAlgo_ShapeProcessor.hxx>

#include <algorithm>
#include <atomic>
#include <mutex>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_map>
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

// ---- Repairing the shapes of a STEP file, later and on all cores ----
//
// A STEP reader repairs every body right after building it (missing curves on
// surfaces, gaps, wrong orientation: OpenCascade's "FixShape"), one after the
// other on one core. Measured on the trial's ten files, that is 90 to 95 % of
// the time between reading the file and the first triangle. The bodies do not
// depend on each other, so here the reader is told to leave them as they are,
// and each is repaired just before it is tessellated, on all cores, with the
// very settings the reader would have used.
//
// How the reader is told: it runs whatever operations its flags name on each
// body. One operation OpenCascade offers and this kernel never uses
// ("SplitCommonVertex") is registered here first, as an operation that only
// writes down the body and the settings; OpenCascade's own registration of
// that name then finds it taken and is skipped. The real repair stays what it
// is in OpenCascade and is run through the same class the reader uses.

struct Repair {
    TopoDS_Shape shape;                          // as built from the file
    XSAlgo_ShapeProcessor::ParameterMap settings; // what the reader would have repaired it with
    TopoDS_Shape fixed;                          // null until repaired
    // For every face of the repaired shape, the face of `shape` it came from.
    std::unordered_map<const void *, TopoDS_Shape> origin;
    int group = 0;                               // repairs that share anything are in one group
    uint32_t faces = 0;                          // how much work it is, roughly
    bool done = false;
};

const char *const kNoteOperation = "SplitCommonVertex";

// Where the reader's bodies are written down while one file is transferred.
thread_local std::vector<Repair> *gNoted = nullptr;

class NoteForRepair : public ShapeProcess_Operator {
    DEFINE_STANDARD_RTTI_INLINE(NoteForRepair, ShapeProcess_Operator)
public:
    bool Perform(const occ::handle<ShapeProcess_Context> &context, const Message_ProgressRange &) override {
        occ::handle<ShapeProcess_ShapeContext> shapes = occ::down_cast<ShapeProcess_ShapeContext>(context);
        if (!gNoted || shapes.IsNull() || shapes->Shape().IsNull()) return false;
        Repair repair;
        repair.shape = shapes->Shape();
        const occ::handle<Resource_Manager> &resources = shapes->ResourceManager();
        if (!resources.IsNull()) {
            for (int reference = 1; reference >= 0; --reference) { // the user's values over the defaults
                for (XSAlgo_ShapeProcessor::ParameterMap::Iterator it(resources->GetMap(reference != 0)); it.More(); it.Next()) {
                    repair.settings.Bind(it.Key(), it.Value());
                }
            }
        }
        gNoted->push_back(repair);
        return false; // nothing was changed
    }
};

// True if the reader can be told to leave the repair to us.
bool canRepairLater() {
    static const bool registered = ShapeProcess::RegisterOperator(kNoteOperation, new NoteForRepair);
    return registered && !std::getenv("PVK_REPAIR_IN_READER");
}

// Repairs one body. Never throws: a body that cannot be repaired stays as it came.
// Stopped through `progress`, the body counts as not repaired.
void repair(Repair &repair, const Message_ProgressRange &progress) {
    if (repair.done) return;
    repair.done = true;
    repair.fixed = repair.shape;
    for (TopExp_Explorer fx(repair.shape, TopAbs_FACE); fx.More(); fx.Next()) {
        repair.origin.emplace(fx.Current().TShape().get(), fx.Current());
    }
    try {
        XSAlgo_ShapeProcessor processor(repair.settings);
        ShapeProcess::OperationsFlags operations;
        operations.set(ShapeProcess::Operation::FixShape);
        Message_ProgressScope scope(progress, nullptr, 1);
        const TopoDS_Shape fixed = processor.ProcessShape(repair.shape, operations, scope.Next());
        if (scope.UserBreak()) {
            repair.done = false;
            repair.fixed.Nullify();
            repair.origin.clear();
            return;
        }
        if (fixed.IsNull()) return;
        repair.fixed = fixed;
        // A face the repair replaced: what stands in its place came from it. The
        // repair's account is by shape without its place in the body.
        const occ::handle<ShapeProcess_ShapeContext> context = processor.GetContext();
        if (context.IsNull()) return;
        const auto &replaced = context->Map();
        if (replaced.IsEmpty()) return;
        for (TopExp_Explorer fx(repair.shape, TopAbs_FACE); fx.More(); fx.Next()) {
            const TopoDS_Shape *instead = replaced.Seek(fx.Current().Located(TopLoc_Location()));
            if (!instead || instead->IsNull()) continue;
            for (TopExp_Explorer nx(*instead, TopAbs_FACE); nx.More(); nx.Next()) {
                repair.origin[nx.Current().TShape().get()] = fx.Current();
            }
        }
    } catch (...) {
        repair.fixed = repair.shape;
    }
}

// A body of a part: which repair it is, and the body as it stands in the part.
struct Piece {
    int repair;
    TopoDS_Shape placed;
};

// One part of the document: its bodies, and faces that belong to no body the reader would have repaired.
struct Part {
    TopoDS_Shape shape;
    uint32_t faceCount = 0;
    std::vector<Piece> pieces;
    std::vector<TopoDS_Face> loose;
    bool ready = false; // repaired and tessellated
};

void findPieces(const TopoDS_Shape &shape, const std::unordered_map<const void *, int> &repairOf, Part &part) {
    const auto found = repairOf.find(shape.TShape().get());
    if (found != repairOf.end()) {
        part.pieces.push_back({found->second, shape});
        return;
    }
    if (shape.ShapeType() == TopAbs_FACE) {
        part.loose.push_back(TopoDS::Face(shape));
        return;
    }
    if (shape.ShapeType() > TopAbs_FACE) return;
    for (TopoDS_Iterator child(shape); child.More(); child.Next()) findPieces(child.Value(), repairOf, part);
}

// A face of a part as it is drawn, and the face of the file it stands for (colours are given to those).
struct DrawnFace {
    TopoDS_Face face;
    TopoDS_Shape original;
};

void drawnFaces(const Part &part, const std::vector<Repair> &repairs, std::vector<DrawnFace> &out) {
    for (const Piece &piece : part.pieces) {
        const Repair &repair = repairs[piece.repair];
        // The body stands in the part moved, and perhaps turned inside out, against how it was repaired.
        const TopLoc_Location move = piece.placed.Location() * repair.shape.Location().Inverted();
        const bool turned = piece.placed.Orientation() != repair.shape.Orientation();
        for (TopExp_Explorer fx(repair.fixed, TopAbs_FACE); fx.More(); fx.Next()) {
            DrawnFace drawn;
            TopoDS_Shape face = fx.Current().Moved(move);
            if (turned) face.Reverse();
            drawn.face = TopoDS::Face(face);
            const auto origin = repair.origin.find(fx.Current().TShape().get());
            if (origin != repair.origin.end()) drawn.original = origin->second.Moved(move);
            out.push_back(drawn);
        }
    }
    for (const TopoDS_Face &face : part.loose) out.push_back({face, face});
}

} // namespace

struct pvk_doc {
    occ::handle<TDocStd_Document> document;
    TopoDS_Compound all; // every free shape, for the bounding box and counts
    double diagonal = 0;
    // Unique parts in document order, and how many of them are tessellated.
    std::vector<Part> parts;
    std::unordered_map<const void *, size_t> partOf; // by the part's shape
    size_t nextPart = 0;
    // The bodies the reader left unrepaired (none for IGES, or when the reader repaired them itself).
    std::vector<Repair> repairs;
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
        std::vector<Repair> noted;
        // Before the first reader exists: its making registers OpenCascade's own operations.
        const bool later = canRepairLater();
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
            if (later) {
                ShapeProcess::OperationsFlags operations;
                operations.set(ShapeProcess::Operation::SplitCommonVertex);
                reader.SetShapeProcessFlags(operations);
                gNoted = &noted;
            }
            struct Forget { ~Forget() { gNoted = nullptr; } } forget;
            const bool built = reader.Transfer(document, building->Start());
            gNoted = nullptr;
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

        // The box of all edges and points. (The box of the surfaces needs their
        // curves on the surfaces, which an unrepaired body may lack: it comes out endless.)
        Bnd_Box box;
        for (TopExp_Explorer ex(doc->all, TopAbs_EDGE); ex.More(); ex.Next()) {
            const TopoDS_Edge &edge = TopoDS::Edge(ex.Current());
            double first = 0, last = 0;
            if (BRep_Tool::Curve(edge, first, last).IsNull()) continue;
            BndLib_Add3dCurve::Add(BRepAdaptor_Curve(edge), 0.0, box);
        }
        for (TopExp_Explorer ex(doc->all, TopAbs_VERTEX); ex.More(); ex.Next()) {
            box.Add(BRep_Tool::Pnt(TopoDS::Vertex(ex.Current())));
        }
        if (box.IsVoid()) {
            delete doc;
            gLastError = "The file contains no geometry.";
            return PVK_ERR_TRANSFER;
        }
        box.Get(out_info->bbox_min[0], out_info->bbox_min[1], out_info->bbox_min[2],
                out_info->bbox_max[0], out_info->bbox_max[1], out_info->bbox_max[2]);
        doc->diagonal = std::sqrt(box.SquareExtent());
        if (const char *forced = std::getenv("PVK_DIAGONAL")) doc->diagonal = std::atof(forced); // for comparing two ways of loading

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
            Part entry;
            entry.shape = part;
            for (TopExp_Explorer fx(part, TopAbs_FACE); fx.More(); fx.Next()) ++entry.faceCount;
            doc->partOf.emplace(part.TShape().get(), doc->parts.size());
            doc->parts.push_back(entry);
        }

        // The bodies left for us to repair, and where each stands in the parts.
        std::unordered_map<const void *, int> repairOf;
        for (Repair &repair : noted) {
            if (repairOf.emplace(repair.shape.TShape().get(), (int)doc->repairs.size()).second) {
                doc->repairs.push_back(std::move(repair));
            }
        }
        for (Part &part : doc->parts) findPieces(part.shape, repairOf, part);
        // Two bodies that share a face, an edge or a point must not be repaired at the
        // same time (the repair writes into them): such bodies get one group.
        {
            std::vector<int> parent(doc->repairs.size());
            for (size_t i = 0; i < parent.size(); ++i) parent[i] = (int)i;
            auto root = [&](int i) {
                while (parent[i] != i) i = parent[i] = parent[parent[i]];
                return i;
            };
            std::unordered_map<const void *, int> owner;
            std::vector<bool> used(doc->repairs.size(), false);
            for (const Part &part : doc->parts) {
                for (const Piece &piece : part.pieces) used[piece.repair] = true;
            }
            for (size_t i = 0; i < doc->repairs.size(); ++i) {
                if (!used[i]) continue;
                NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> inside;
                TopExp::MapShapes(doc->repairs[i].shape, inside, false, false);
                for (int k = 1; k <= inside.Extent(); ++k) {
                    if (inside(k).ShapeType() == TopAbs_FACE) ++doc->repairs[i].faces;
                    const auto first = owner.emplace(inside(k).TShape().get(), (int)i);
                    if (!first.second) parent[root((int)i)] = root(first.first->second);
                }
            }
            for (size_t i = 0; i < doc->repairs.size(); ++i) doc->repairs[i].group = root((int)i);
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
        const size_t firstPart = doc->nextPart;
        while (doc->nextPart < doc->parts.size() &&
               (face_budget == 0 || batchFaces == 0 || batchFaces < face_budget)) {
            batchFaces += doc->parts[doc->nextPart].faceCount;
            ++doc->nextPart;
        }
        const bool done = doc->nextPart >= doc->parts.size();
        if (out_done) *out_done = done ? 1 : 0;

        // The batch's bodies are repaired first, on all cores: one task per group
        // of bodies that share something, the largest groups first.
        {
            occ::handle<Progress> repairing = new Progress(progress, context, 1);
            std::unordered_map<int, std::vector<int>> byGroup;
            for (size_t p = firstPart; p < doc->nextPart; ++p) {
                for (const Piece &piece : doc->parts[p].pieces) {
                    Repair &repair = doc->repairs[piece.repair];
                    if (repair.done) continue;
                    std::vector<int> &group = byGroup[repair.group];
                    if (std::find(group.begin(), group.end(), piece.repair) == group.end()) group.push_back(piece.repair);
                }
            }
            std::vector<std::vector<int>> tasks;
            for (auto &entry : byGroup) tasks.push_back(std::move(entry.second));
            // The largest first: the batch is done when its largest body is, so that one must not start last.
            auto work = [&](const std::vector<int> &task) {
                uint64_t faces = 0;
                for (int index : task) faces += doc->repairs[index].faces;
                return faces;
            };
            std::sort(tasks.begin(), tasks.end(), [&](const std::vector<int> &a, const std::vector<int> &b) {
                const uint64_t fa = work(a), fb = work(b);
                return fa != fb ? fa > fb : a.front() < b.front();
            });
            // One share of the progress for each task, handed out here: the tasks run on other threads.
            Message_ProgressScope whole(repairing->Start(), "repair", (double)std::max<size_t>(tasks.size(), 1));
            std::vector<Message_ProgressRange> shares;
            shares.reserve(tasks.size());
            for (size_t t = 0; t < tasks.size(); ++t) shares.push_back(whole.Next());
            const bool debug = std::getenv("PVK_DEBUG") != nullptr;
            std::vector<double> seconds(tasks.size(), 0);
            const double started = now();
            OSD_Parallel::For(0, (int)tasks.size(), [&](int t) {
                const double from = now();
                Message_ProgressScope share(shares[t], nullptr, (double)tasks[t].size());
                for (int index : tasks[t]) {
                    if (!share.More()) return;
                    repair(doc->repairs[index], share.Next());
                }
                seconds[t] = now() - from;
            });
            if (debug && !tasks.empty()) {
                double sum = 0, longest = 0;
                size_t most = 0;
                for (size_t t = 0; t < tasks.size(); ++t) {
                    sum += seconds[t];
                    longest = std::max(longest, seconds[t]);
                    most = std::max(most, tasks[t].size());
                }
                std::fprintf(stderr, "  repair: %zu bodies in %zu tasks (largest task %zu bodies), %.2f s of work, longest task %.2f s, took %.2f s\n",
                             doc->repairs.size(), tasks.size(), most, sum, longest, now() - started);
            }
            if (repairing->Cancelled()) {
                doc->nextPart = firstPart;
                return PVK_ERR_CANCELLED;
            }
        }
        for (size_t p = firstPart; p < doc->nextPart; ++p) {
            for (const Piece &piece : doc->parts[p].pieces) builder.Add(batch, doc->repairs[piece.repair].fixed);
            for (const TopoDS_Face &face : doc->parts[p].loose) builder.Add(batch, face);
        }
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
                // The batch is taken again by a later call.
                doc->nextPart = firstPart;
                return PVK_ERR_CANCELLED;
            }
        }
        for (size_t p = firstPart; p < doc->nextPart; ++p) doc->parts[p].ready = true;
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
            const auto known = doc->partOf.find(part.TShape().get());
            if (known == doc->partOf.end() || !doc->parts[known->second].ready) continue;
            std::vector<DrawnFace> drawn;
            drawnFaces(doc->parts[known->second], doc->repairs, drawn);
            // The part as this label has it may stand elsewhere than the one first met.
            const TopLoc_Location partMove = part.Location() * doc->parts[known->second].shape.Location().Inverted();
            FaceColorMap colors;
            collectFaceColors(node.RefLabel, node.Style, colors);
            const uint32_t partColor =
                node.Style.IsSetColorSurf() ? packColor(node.Style.GetColorSurfRGBA()) : kDefaultColor;
            const gp_Trsf placement = node.Location.Transformation();
            for (const DrawnFace &each : drawn) {
                const TopoDS_Face face = TopoDS::Face(each.face.Moved(partMove));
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
                if (!each.original.IsNull()) colors.Find(each.original.Moved(partMove), item.color);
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
