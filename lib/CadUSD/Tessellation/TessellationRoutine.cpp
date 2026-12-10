
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>

#include <BOPAlgo_Splitter.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepExtrema_MapOfIntegerPackedMapOfInteger.hxx>
#include <BRepExtrema_SelfIntersection.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAbs_Shape.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <GeomLProp_SLProps.hxx>
#include <IMeshTools_Parameters.hxx>
#include <Message_ProgressIndicator.hxx>
#include <Message_ProgressRange.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <ShapeFix_Shape.hxx>
#include <Standard_Failure.hxx>
#include <Standard_Handle.hxx>
#include <TDF_Label.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_HSequenceOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#pragma push_macro("Handle")
#undef Handle

#include <pxr/pxr.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usdGeom/imageable.h>

#include <pxr/base/gf/vec2f.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/vt/array.h>
#include <pxr/base/work/loops.h>
#include <pxr/base/work/workTBB/loops_impl.h>

#pragma pop_macro("Handle")

#include "CadUSD/Logger.h"
#include "CadUSD/Tessellation/DeadlineProgressIndicator.h"
#include "CadUSD/Tessellation/TessellationRoutine.h"
#include "CadUSD/Tessellation/TessellationUtils.h"

#include "CadUSD/UsdUtils.h"

PXR_NAMESPACE_USING_DIRECTIVE

namespace CadUSD {

// Removes faces that have an edge tolerance larger than the face itself
// In some cases, an edge's 3D curve and its curve on the face differ beyond
// what shape heals can accomplish in a reasonable amount of time (or at all).
static int removeBrokenFaces(TopoDS_Shape& shape, const std::string& protoName) {
    occt::handle<BRepTools_ReShape> reshape = new BRepTools_ReShape();
    int removed = 0;
    for (TopExp_Explorer fx(shape, TopAbs_FACE); fx.More(); fx.Next()) {
        const TopoDS_Face& face = TopoDS::Face(fx.Current());

        // Find the max tolerance as a comparison point  
        double maxTol = 0.0;
        for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next())
            maxTol = std::max(maxTol, BRep_Tool::Tolerance(TopoDS::Edge(ex.Current())));

        // Compute the bounding box of the part 
        Bnd_Box box;
        BRepBndLib::Add(face, box, Standard_False);
        const double size = box.IsVoid() ? 0.0 : std::sqrt(box.SquareExtent());

        // Skip the common case which is when 
        // the tolarance is larger than the face
        if (maxTol <= size) 
            continue; 
        
        // This factor is a reasonable based on testing 
        constexpr double growthFactor = 1000.0; 
        bool broken = maxTol > growthFactor * size;
        if (!broken) { 
            broken = !BRepCheck_Analyzer(face, Standard_False).IsValid();
            continue;
        }
        reshape->Remove(face);
        ++removed;
        LOG_WARN("Part " + protoName + ": leaving out a broken face (size " + std::to_string(size) +
                 ", edge tolerance " + std::to_string(maxTol) + ") - its boundary cannot be meshed");
    }
    if (removed) 
        shape = reshape->Apply(shape);

    return removed;
}

void GenericParams::populateParams(const AutolibCadTessellationAPI &api) {
    updateIfAuthored(api.GetCadRenderPurposeThresholdAttr(), &renderPurposeThreshold);
}

bool TessellationRoutine::tessellate(const TopoDS_Shape& defShape,
                                     const TessParams& params,
                                     const SdfPath& protoPath) {
    using Clock = std::chrono::high_resolution_clock;
    using Seconds = std::chrono::duration<double>;

    auto tessellateStart = Clock::now();

    std::string protoName = protoPath.GetAsString();

    TopoDS_Shape fixedShape = defShape;
    if (params.mesh.enableRepairPass) {
        LOG_DEBUG("  -> tessellatePart: ShapeFix_Shape (Repair pass)");
        ShapeFix_Shape fixer(defShape);
        fixer.SetPrecision(params.mesh.fixPrecision);
        fixer.SetMaxTolerance(params.mesh.fixTolerance);

        bool fixTimedOut = runWithDeadline(std::chrono::milliseconds(params.mesh.fixTimeout),
                                           "ShapeFix_Shape for part " + protoName + ": ", fixer);

        if (fixTimedOut) {
            LOG_DEBUG("  -> ShapeFix_Shape timed out, proceeding with partial repair");
        }

        fixedShape = fixer.Shape();
    }

    removeBrokenFaces(fixedShape, protoName);

    LOG_DEBUG("  -> tessellatePart: BRepTools::Clean");
    BRepTools::Clean(fixedShape); // remove previously created tessellations for this part

    double diagonal = computeBoundingBoxDiagonal(fixedShape);

    renderOnly = params.generic.renderPurposeThreshold != std::numeric_limits<double>::infinity() &&
                 diagonal < params.generic.renderPurposeThreshold;

    IMeshTools_Parameters meshParams;
    meshParams.InParallel = false;
    meshParams.Deflection = diagonal * params.mesh.linearDeflection;
    meshParams.Angle = params.mesh.angularDeflection; // in radians
    meshParams.MinSize = meshParams.Deflection * params.mesh.minSize;

    LOG_DEBUG("  -> tessellatePart: BRepMesh_IncrementalMesh");
    BRepMesh_IncrementalMesh mesher;
    mesher.SetShape(fixedShape);
    mesher.ChangeParameters() = meshParams;

    bool meshTimedOut = runWithDeadline(std::chrono::milliseconds(params.mesh.meshTimeout),
                                        "BRepMesh_IncrementalMesh for part " + protoName + ": ", mesher);

    if (meshTimedOut) {
        LOG_DEBUG("  -> BRepMesh_IncrementalMesh timed out"); // Some faces will have null triangulations
    }

    int maxPasses = params.mesh.maxRemeshPasses;
    IMeshTools_Parameters repairParams = meshParams;

    // repeat check for self-intersections
    // if fail, refine the mesh until there are none
    // or we hit the max pass count.

    // important note this is on the whole shape
    // not just the intersected shapes,
    // so the edge walk later works

    LOG_DEBUG("  -> tessellatePart: Starting remesh passes (" + std::to_string(maxPasses) + ")");
    for (int pass = 0; pass < maxPasses; ++pass) {
        LOG_DEBUG("  Running self-intersection check (pass " + std::to_string(pass) + ")");
        BRepExtrema_SelfIntersection checker(fixedShape, params.mesh.selfIntersectionThreshold);
        LOG_DEBUG("  -> checker.Perform()");
        checker.Perform();

        if (!checker.IsDone()) {
            LOG_DEBUG("  -> checker not done, breaking");
            break;
        }

        LOG_DEBUG("  -> checker getting OverlapElements");
        const BRepExtrema_MapOfIntegerPackedMapOfInteger& overlaps = checker.OverlapElements();

        if (overlaps.IsEmpty()) {
            LOG_DEBUG("  No interesections found.");
            break;
        }

        LOG_DEBUG("  Found overlaps. Remeshing with finer parameters.");

        repairParams.Deflection *= 0.5;
        repairParams.Angle *= 0.5;

        LOG_DEBUG("  -> BRepTools::Clean (repair)");
        BRepTools::Clean(fixedShape);
        BRepMesh_IncrementalMesh remesher;
        remesher.SetShape(fixedShape);
        remesher.ChangeParameters() = repairParams;

        bool remeshTimedOut = runWithDeadline(std::chrono::milliseconds(params.mesh.remeshTimeout),
                                              "BRepMesh_IncrementalMesh for part " + protoName + ": ", remesher);

        if (remeshTimedOut) {
            LOG_DEBUG("  -> BRepMesh_IncrementalMesh (repair) timed out");
            break;
        }
    }

    auto meshEnd = Clock::now();
    LOG_DEBUG("  Mesh time: " + std::to_string(Seconds(meshEnd - tessellateStart).count()) + " s");

    bool instSuccess = true;
#ifdef WITH_QUADRIFLOW
    try {
        instSuccess = instRoutine.tessellate(fixedShape, params, protoPath);
    } catch (std::exception& e) {
        LOG_ERR(e.what());
    }
#endif

    bool meshSuccess = meshRoutine.tessellate(fixedShape, params, protoPath);
    bool sketchSuccess = sketchRoutine.tessellate(fixedShape, params, protoPath);

    return instSuccess && meshSuccess && sketchSuccess;
}

bool TessellationRoutine::writePartMember(UsdStageRefPtr stage,
                                          SdfPath& partPath) const {
    bool sketchSuccess = sketchRoutine.writePartMember(stage, partPath);
    bool meshSuccess = meshRoutine.writePartMember(stage, partPath);

    return meshSuccess && sketchSuccess;
}

bool TessellationRoutine::definePrim(UsdStageRefPtr stage,
                                     const SdfPath& protoPath,
                                     const TessParams& params) const {
    UsdPrim protoPrim = stage->GetPrimAtPath(protoPath);
    if (renderOnly)
        UsdGeomImageable(protoPrim).CreatePurposeAttr();

#ifdef WITH_QUADRIFLOW
    bool instDefined = instRoutine.definePrim(stage, protoPath, params);
#else
    bool instDefined = true;
#endif
    bool meshDefined = meshRoutine.definePrim(stage, protoPath, params);
    bool sketchDefined = sketchRoutine.definePrim(stage, protoPath, params);
    return instDefined && meshDefined && sketchDefined;
}

bool TessellationRoutine::writePrim(UsdStageRefPtr stage,
                                    const SdfPath& protoPath,
                                    const SdfPath& partPath,
                                    const TessParams& params) const {
    UsdPrim protoPrim = stage->GetPrimAtPath(protoPath);
    if (renderOnly)
        UsdGeomImageable(protoPrim).CreatePurposeAttr().Set(UsdGeomTokens->render);

#ifdef WITH_QUADRIFLOW
    bool instWritten = instRoutine.writePrim(stage, protoPath, params);
#else
    bool instWritten = true;
#endif
    bool meshWritten = meshRoutine.writePrim(stage, protoPath, partPath, params);
    bool sketchWritten = sketchRoutine.writePrim(stage, protoPath, partPath, params);
    return instWritten && meshWritten && sketchWritten;
}

void TessellationRoutine::clearPrim(UsdStageRefPtr stage,
                                    const SdfPath& protoPath) const {
#ifdef WITH_QUADRIFLOW
    instRoutine.clearPrim(stage, protoPath);
#endif
    meshRoutine.clearPrim(stage, protoPath);
    sketchRoutine.clearPrim(stage, protoPath);
}

size_t TessellationRoutine::size() const {
    return meshRoutine.size() + sketchRoutine.size();
}

} // namespace CadUSD
