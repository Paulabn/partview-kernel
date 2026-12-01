// PVKernel implementation: STEP / IGES -> exact geometry -> triangles.
//
// Published under the GNU Lesser General Public License, version 2.1, with
// the Open CASCADE exception, like the library it is linked with.
#include "PVKernel.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBndLib.hxx>
#include <BRepLib_ToolTriangulatedShape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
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
#include <TDataStd_Name.hxx>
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
#include <condition_variable>
#include <mutex>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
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

// How many faces go into one tessellator call. The tessellator keeps about
// 110 KB of working memory per face until its call returns, and every core
// has a call of its own running: measured on an iPad with eight cores, a
// 50 MB assembly peaked at 1.2 GB with 1,000 faces per call. The size of the
// calls makes no difference to the time.
const size_t kFacesPerMeshCall = 100;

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
    bool ready = false; // repaired and tessellated (written by the making thread, read under the document's lock)
    bool alone = true;  // shares nothing with another part: its task is this part only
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

// Tells OpenCascade's algorithms to stop, from whichever thread they run on.
class Stopper : public Message_ProgressIndicator {
    DEFINE_STANDARD_RTTI_INLINE(Stopper, Message_ProgressIndicator)
public:
    explicit Stopper(const std::atomic<bool> &stop) : myStop(stop) {}

protected:
    bool UserBreak() override { return myStop.load(); }
    void Show(const Message_ProgressScope &, const bool) override {}

private:
    const std::atomic<bool> &myStop;
};

struct pvk_doc {
    occ::handle<TDocStd_Document> document;
    TopoDS_Compound all; // every free shape, for the bounding box and counts
    double diagonal = 0;
    // Unique parts in document order.
    std::vector<Part> parts;
    std::unordered_map<const void *, size_t> partOf; // by the part's shape
    // The bodies the reader left unrepaired (none for IGES, or when the reader repaired them itself).
    std::vector<Repair> repairs;
    // The assembly's tree (pvk_tree): its places, their names, and each place's number by its path in the document.
    std::vector<pvk_node> tree;
    std::vector<std::string> names;
    std::unordered_map<std::string, int32_t> placeOf;
    // What can be made at the same time: parts that share nothing. Parts that share a
    // body, a face, an edge or a point are one task (repairing and tessellating write
    // into them). The largest first: the whole is done when its largest part is.
    std::vector<std::vector<size_t>> tasks;

    // The making (pvk_tessellate): one thread hands the tasks to all cores and
    // lists each part as it becomes ready; the caller takes them from the list.
    std::thread maker;
    std::mutex mutex;
    std::condition_variable changed;
    std::vector<size_t> finished; // ready and not yet handed out
    size_t made = 0;              // parts ready so far
    bool makerDone = false;
    bool started = false;
    std::atomic<bool> stop{false};
    IMeshTools_Parameters meshing;
    uint32_t missing = 0; // faces without triangles, so far

    ~pvk_doc() {
        stop.store(true);
        if (maker.joinable()) maker.join();
    }
};

namespace {

// Makes one part ready to draw: repairs its bodies, then tessellates it. Never throws.
void makePart(pvk_doc *doc, Part &part, const Message_ProgressRange &progress) {
    try {
        Message_ProgressScope scope(progress, nullptr, (double)part.pieces.size() + 1);
        for (const Piece &piece : part.pieces) {
            if (!scope.More()) return;
            repair(doc->repairs[piece.repair], scope.Next());
        }
        if (!scope.More()) return;
        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> faces;
        for (const Piece &piece : part.pieces) TopExp::MapShapes(doc->repairs[piece.repair].fixed, TopAbs_FACE, faces);
        for (const TopoDS_Face &face : part.loose) faces.Add(face);
        // The tessellator keeps about 110 KB of working memory per face until
        // its call returns, so it is fed a limited number of faces at a time.
        size_t chunkFaces = kFacesPerMeshCall;
        if (const char *env = std::getenv("PVK_CHUNK")) chunkFaces = (size_t)std::atol(env);
        if (chunkFaces == 0) chunkFaces = (size_t)std::max(faces.Extent(), 1);
        BRep_Builder builder;
        Message_ProgressScope meshing(scope.Next(), nullptr, (double)std::max(faces.Extent(), 1));
        for (int first = 1; first <= faces.Extent() && meshing.More(); first += (int)chunkFaces) {
            TopoDS_Compound chunk;
            builder.MakeCompound(chunk);
            const int last = std::min(faces.Extent(), first + (int)chunkFaces - 1);
            for (int i = first; i <= last; ++i) builder.Add(chunk, faces(i));
            BRepMesh_IncrementalMesh mesher(chunk, doc->meshing, meshing.Next(last - first + 1));
        }
        if (!meshing.More()) return;
        // Exact surface normals, once per face.
        for (int i = 1; i <= faces.Extent(); ++i) {
            const TopoDS_Face &face = TopoDS::Face(faces(i));
            TopLoc_Location loc;
            const occ::handle<Poly_Triangulation> &tri = BRep_Tool::Triangulation(face, loc);
            if (!tri.IsNull() && tri->NbTriangles() > 0) BRepLib_ToolTriangulatedShape::ComputeNormals(face, tri);
        }
    } catch (...) {
        // The part is shown as far as it got.
    }
}

// The making thread: every task on whichever core is free, each part listed when it is ready.
void makeAll(pvk_doc *doc) {
    try {
        occ::handle<Stopper> stopper = new Stopper(doc->stop);
        // One share of the progress for each task, handed out here: the tasks run on other threads.
        Message_ProgressScope whole(stopper->Start(), nullptr, (double)std::max<size_t>(doc->tasks.size(), 1));
        std::vector<Message_ProgressRange> shares;
        shares.reserve(doc->tasks.size());
        for (size_t t = 0; t < doc->tasks.size(); ++t) shares.push_back(whole.Next());
        OSD_Parallel::For(0, (int)doc->tasks.size(), [&](int t) {
            Message_ProgressScope share(shares[t], nullptr, (double)doc->tasks[t].size());
            for (size_t index : doc->tasks[t]) {
                if (!share.More()) return;
                makePart(doc, doc->parts[index], share.Next());
                if (doc->stop.load()) return;
                {
                    std::lock_guard<std::mutex> lock(doc->mutex);
                    doc->parts[index].ready = true;
                    doc->finished.push_back(index);
                    ++doc->made;
                }
                doc->changed.notify_all();
            }
        });
    } catch (...) {
    }
    {
        std::lock_guard<std::mutex> lock(doc->mutex);
        doc->makerDone = true;
    }
    doc->changed.notify_all();
}

} // namespace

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
        // The assembly's tree: every place in the order of the file, a sub-assembly before what it holds.
        {
            std::vector<int32_t> above; // the place open at each depth
            for (XCAFPrs_DocumentExplorer ex(document, XCAFPrs_DocumentExplorerFlags_NoStyle); ex.More(); ex.Next()) {
                const XCAFPrs_DocumentNode &node = ex.Current();
                const int depth = ex.CurrentDepth();
                above.resize((size_t)std::max(depth, 0) + 1, -1);
                pvk_node place;
                place.parent = depth > 0 ? above[(size_t)depth - 1] : -1;
                place.is_part = node.IsAssembly ? 0 : 1;
                place.name = nullptr;
                // The part's own name; failing that, the name of its place.
                std::string name;
                for (const TDF_Label &label : {node.RefLabel, node.Label}) {
                    occ::handle<TDataStd_Name> attribute;
                    if (!name.empty() || label.IsNull() || !label.FindAttribute(TDataStd_Name::GetID(), attribute)) continue;
                    const TCollection_ExtendedString &text = attribute->Get();
                    std::vector<char> utf8((size_t)text.LengthOfCString() + 1, 0);
                    Standard_PCharacter into = utf8.data();
                    text.ToUTF8CString(into);
                    name = utf8.data();
                }
                const int32_t index = (int32_t)doc->tree.size();
                above[(size_t)depth] = index;
                doc->tree.push_back(place);
                doc->names.push_back(name);
                doc->placeOf.emplace(node.Id.ToCString(), index);
            }
            for (size_t i = 0; i < doc->tree.size(); ++i) doc->tree[i].name = doc->names[i].c_str();
        }

        // What can be made at the same time: parts that share nothing (see `tasks`).
        {
            std::vector<size_t> parent(doc->parts.size());
            for (size_t i = 0; i < parent.size(); ++i) parent[i] = i;
            auto root = [&](size_t i) {
                while (parent[i] != i) i = parent[i] = parent[parent[i]];
                return i;
            };
            std::unordered_map<const void *, size_t> owner;
            for (size_t i = 0; i < doc->parts.size(); ++i) {
                NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> inside;
                TopExp::MapShapes(doc->parts[i].shape, inside, false, false);
                for (int k = 1; k <= inside.Extent(); ++k) {
                    const auto first = owner.emplace(inside(k).TShape().get(), i);
                    if (!first.second) parent[root(i)] = root(first.first->second);
                }
            }
            std::unordered_map<size_t, size_t> taskOf;
            std::vector<uint64_t> work;
            for (size_t i = 0; i < doc->parts.size(); ++i) {
                const auto place = taskOf.emplace(root(i), doc->tasks.size());
                if (place.second) {
                    doc->tasks.emplace_back();
                    work.push_back(0);
                }
                doc->tasks[place.first->second].push_back(i);
                work[place.first->second] += doc->parts[i].faceCount;
            }
            std::vector<size_t> order(doc->tasks.size());
            for (size_t i = 0; i < order.size(); ++i) order[i] = i;
            std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return work[a] != work[b] ? work[a] > work[b] : a < b; });
            std::vector<std::vector<size_t>> sorted;
            for (size_t i : order) sorted.push_back(std::move(doc->tasks[i]));
            doc->tasks = std::move(sorted);
            for (const std::vector<size_t> &task : doc->tasks) {
                for (size_t index : task) doc->parts[index].alone = task.size() == 1;
            }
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
    if (out_done) *out_done = 0;
    gLastError.clear();
    try {
        const double t0 = now();
        if (!doc->started) {
            doc->started = true;
            doc->meshing.Deflection = std::max(doc->diagonal * relative_deflection, 1e-6);
            doc->meshing.Angle = angular_deflection;
            doc->meshing.Relative = false;
            doc->meshing.InParallel = true;
            doc->maker = std::thread(makeAll, doc);
        }
        // Waits for parts to become ready: for all of them, or for as many as the budget asks.
        std::vector<bool> fresh(doc->parts.size(), false);
        uint32_t freshFaces = 0;
        bool done = false, any = false, stopped = false;
        double madeShare = 1;
        {
            std::unique_lock<std::mutex> lock(doc->mutex);
            for (;;) {
                for (size_t index : doc->finished) {
                    fresh[index] = true;
                    freshFaces += doc->parts[index].faceCount;
                    any = true;
                }
                doc->finished.clear();
                if (doc->makerDone) {
                    done = true;
                    break;
                }
                if (any && face_budget != 0 && freshFaces >= face_budget) break;
                if (progress) {
                    // Until the first part is ready the work is mostly repairing bodies.
                    const int stage = doc->made == 0 ? 1 : 2;
                    const double fraction = doc->parts.empty() ? 0 : (double)doc->made / (double)doc->parts.size();
                    lock.unlock();
                    stopped = progress(stage, fraction, context) != 0;
                    lock.lock();
                    if (stopped) break;
                }
                doc->changed.wait_for(lock, std::chrono::milliseconds(50));
            }
            if (!doc->parts.empty()) madeShare = (double)doc->made / (double)doc->parts.size();
        }
        // What is handed over now is triangles: said also for a file so small that it was never asked about.
        if (!stopped && any && progress) {
            stopped = progress(2, madeShare, context) != 0;
        }
        if (stopped || doc->stop.load()) {
            // Nothing more can be made from this document.
            doc->stop.store(true);
            if (doc->maker.joinable()) doc->maker.join();
            return PVK_ERR_CANCELLED;
        }
        if (done && doc->maker.joinable()) doc->maker.join();
        if (out_done) *out_done = done ? 1 : 0;
        const double t1 = now();

        // Pass 1: list every face of every part instance, with its colour.
        std::vector<FaceInstance> items;
        std::vector<pvk_range> ranges;
        uint32_t vertexCount = 0, indexCount = 0, missing = 0;
        for (XCAFPrs_DocumentExplorer ex(doc->document, XCAFPrs_DocumentExplorerFlags_OnlyLeafNodes);
             ex.More(); ex.Next()) {
            const XCAFPrs_DocumentNode &node = ex.Current();
            if (!node.Style.IsVisible()) continue;
            TopoDS_Shape part = XCAFDoc_ShapeTool::GetShape(node.RefLabel);
            if (part.IsNull()) continue;
            const auto known = doc->partOf.find(part.TShape().get());
            if (known == doc->partOf.end() || !fresh[known->second]) continue;
            std::vector<DrawnFace> drawn;
            drawnFaces(doc->parts[known->second], doc->repairs, drawn);
            // The part as this label has it may stand elsewhere than the one first met.
            const TopLoc_Location partMove = part.Location() * doc->parts[known->second].shape.Location().Inverted();
            FaceColorMap colors;
            collectFaceColors(node.RefLabel, node.Style, colors);
            const uint32_t partColor =
                node.Style.IsSetColorSurf() ? packColor(node.Style.GetColorSurfRGBA()) : kDefaultColor;
            const gp_Trsf placement = node.Location.Transformation();
            const uint32_t firstIndex = indexCount;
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
            }
            if (indexCount > firstIndex) {
                const auto place = doc->placeOf.find(node.Id.ToCString());
                ranges.push_back({place == doc->placeOf.end() ? -1 : place->second, firstIndex, indexCount - firstIndex});
            }
        }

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
        // What has been handed over is not needed again: its triangles go, and the repaired
        // bodies with them. (A part that shares something with another may still be read by
        // the thread that makes the other; those are left until the document is closed.)
        for (size_t index = 0; index < doc->parts.size(); ++index) {
            Part &part = doc->parts[index];
            if (!fresh[index] || !part.alone) continue;
            for (const Piece &piece : part.pieces) {
                Repair &repair = doc->repairs[piece.repair];
                if (!repair.fixed.IsNull()) BRepTools::Clean(repair.fixed, true);
                repair.fixed.Nullify();
                repair.origin.clear();
            }
            for (const TopoDS_Face &face : part.loose) BRepTools::Clean(face, true);
            part.pieces.clear();
            part.loose.clear();
        }
        const double t2 = now();

        out_mesh->ranges = (pvk_range *)std::malloc(std::max<size_t>(ranges.size(), 1) * sizeof(pvk_range));
        if (out_mesh->ranges) {
            std::memcpy(out_mesh->ranges, ranges.data(), ranges.size() * sizeof(pvk_range));
            out_mesh->range_count = (uint32_t)ranges.size();
        }
        out_mesh->vertices = vertices;
        out_mesh->indices = indices;
        out_mesh->vertex_count = vertexCount;
        out_mesh->index_count = indexCount;
        out_mesh->triangle_count = indexCount / 3;
        out_mesh->face_instance_count = (uint32_t)items.size();
        doc->missing += missing;
        out_mesh->faces_without_mesh = done ? doc->missing : 0;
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

const pvk_node *pvk_tree(const pvk_doc *doc, int32_t *out_count) {
    if (out_count) *out_count = doc ? (int32_t)doc->tree.size() : 0;
    return doc && !doc->tree.empty() ? doc->tree.data() : nullptr;
}

void pvk_mesh_free(pvk_mesh *mesh) {
    std::free(mesh->vertices);
    std::free(mesh->indices);
    std::free(mesh->ranges);
    std::memset(mesh, 0, sizeof(*mesh));
}

void pvk_close(pvk_doc *doc) { delete doc; }

} // extern "C"
