#include <limits>
#include <utility>
#include <vector>

#pragma push_macro("Handle")
#undef Handle

#include <pxr/pxr.h>
#include <pxr/base/gf/range3d.h>
#include <pxr/base/gf/vec3f.h>
#include <pxr/base/vt/array.h>
#include <pxr/usd/sdf/changeBlock.h>
#include <pxr/usd/sdf/path.h>
#include <pxr/usd/usd/prim.h>
#include <pxr/usd/usd/stage.h>
#include <pxr/usd/usdGeom/bboxCache.h>
#include <pxr/usd/usdGeom/modelAPI.h>
#include <pxr/usd/usdGeom/tokens.h>

#pragma pop_macro("Handle")

#include "CadUSD/CadUsdPipeline.h"
#include "CadUSD/Logger.h"
#include "CadUSD/OpenCascadeAssembly.h"

PXR_NAMESPACE_USING_DIRECTIVE

namespace CadUSD {

// To speed usd stage openning and viewing authoring a extentsHint on every assembly node 
// so bbox queries can stop at model prims instead of walking the geometry underneath them.
bool CadUsdPipeline::writeAssemblyExtentsHints(const PrototypeContainer& proto,
                                               const std::vector<SdfPath>& nodePaths) {
    LOG_SCOPED_TIMER("writeAssemblyExtentsHints");
    const UsdStageRefPtr& stage = proto.stage;

    const TfTokenVector purposes = {UsdGeomTokens->default_, UsdGeomTokens->render, UsdGeomTokens->proxy,
                                    UsdGeomTokens->guide};

    UsdGeomBBoxCache cache(UsdTimeCode::Default(), purposes, false, true);

    // We compute it ahead of time and then write it in one huge SdfChangeBlock
    std::vector<std::pair<UsdPrim, VtVec3fArray>> results;
    results.reserve(nodePaths.size() + 1);

    for (const SdfPath& path : nodePaths) {
        if (path.IsEmpty())
            continue;
        UsdPrim prim = stage->GetPrimAtPath(path);
        if (!prim)
            continue;
        VtVec3fArray hint = UsdGeomModelAPI(prim).ComputeExtentsHint(cache);
        if (!hint.empty())
            results.emplace_back(prim, std::move(hint));
    }

    // Container hint = bound of /Assembly in the container's space. ComputeExtentsHint on the
    // container itself would also union /Prototypes, which sits under it at the origin.
    UsdPrim containerPrim = stage->GetPrimAtPath(pathConfig.containerPrimPath);
    UsdPrim assemblyPrim = stage->GetPrimAtPath(pathConfig.assemblyPath);
    if (containerPrim && assemblyPrim) {
        const float big = std::numeric_limits<float>::max();
        VtVec3fArray hint;
        bool anyNonEmpty = false;
        for (const TfToken& purpose : purposes) {
            cache.SetIncludedPurposes({purpose});
            const GfRange3d r = cache.ComputeRelativeBound(assemblyPrim, containerPrim).ComputeAlignedRange();
            if (r.IsEmpty()) {
                hint.push_back(GfVec3f(big));
                hint.push_back(GfVec3f(-big));
                continue;
            }
            anyNonEmpty = true;
            hint.push_back(GfVec3f(r.GetMin()));
            hint.push_back(GfVec3f(r.GetMax()));
        }
        if (anyNonEmpty)
            results.emplace_back(containerPrim, std::move(hint));
    }

    {
        SdfChangeBlock block;
        for (auto& [prim, hint] : results)
            UsdGeomModelAPI(prim).SetExtentsHint(hint);
    }

    LOG_DEBUG("Authored extentsHint on " + std::to_string(results.size()) + " prims");
    return true;
}

} // namespace CadUSD
