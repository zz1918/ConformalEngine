#include <emscripten/bind.h>
#include <emscripten/val.h>
#include "EngineAPI.hpp"

using namespace emscripten;

val getFaceFieldView(ConformalEngine& eng, int face_id, const std::string& field) {
    const auto& data = eng.getFaceField(face_id, field);
    return val(typed_memory_view(data.size(), data.data()));
}

EMSCRIPTEN_BINDINGS(ConformalEarth) {
    value_object<ShipEnvironment>("ShipEnvironment")
        .field("wind_u_east", &ShipEnvironment::wind_u_east)
        .field("wind_v_north", &ShipEnvironment::wind_v_north)
        .field("wind_speed", &ShipEnvironment::wind_speed)
        .field("wind_bearing_deg", &ShipEnvironment::wind_bearing_deg)
        .field("topo_h", &ShipEnvironment::topo_h)
        .field("sdf_coast", &ShipEnvironment::sdf_coast)
        .field("temperature_k", &ShipEnvironment::temperature_k)
        .field("is_land", &ShipEnvironment::is_land);

    class_<ConformalEngine>("ConformalEngine")
        .constructor<int>()
        .function("resolution", &ConformalEngine::resolution)
        .function("haloWidth", &ConformalEngine::haloWidth)
        .function("stride", &ConformalEngine::stride)
        .function("loadConfigJSON", &ConformalEngine::loadConfigJSON)
        .function("loadCompressedSDF", &ConformalEngine::loadCompressedSDF)
        .function("loadTopographySH", &ConformalEngine::loadTopographySH)
        .function("stepSimulation", &ConformalEngine::stepSimulation)
        .function("sampleShipEnvironment", &ConformalEngine::sampleShipEnvironment)
        .function("getFaceFieldView", &getFaceFieldView);
}
