#include "uld_occ_observer/observation_evidence.hpp"
#include "uld_occ_observer/observation_fingerprint.hpp"
#include <chrono>
#include <yaml-cpp/yaml.h>

namespace uld_occ_observer {
ObservationEvidence::ObservationEvidence(const std::filesystem::path& directory,
    std::shared_ptr<const UldDomain> domain, DepthZConfig depth, std::uint64_t byte_limit)
    : directory_(directory), domain_(std::move(domain)), depth_(depth), limit_(byte_limit) {
  if (!std::filesystem::create_directory(directory_)) throw Error("EVIDENCE_DIRECTORY_EXISTS");
  stream_.open(directory_/"observations.yaml", std::ios::binary);
  if (!stream_) throw Error("EVIDENCE_OPEN_FAILED");
}
void ObservationEvidence::record(const OpticalObservation& observation,
                                 const UpdateReceipt& receipt) noexcept {
  if (closed_ || !complete_) return;
  try {
    const auto start = std::chrono::steady_clock::now();
    YAML::Node row;
    row["sensor_id"] = observation.identity.sensor_id;
    row["observation_id"] = observation.identity.observation_id;
    row["input_stamp_ns"] = observation.identity.stamp_ns;
    row["optical_frame"] = observation.identity.optical_frame;
    row["clock_domain"] = observation.identity.clock_domain;
    row["status"] = receipt.status;
    row["epoch"] = receipt.identity.epoch;
    row["map_revision"] = receipt.identity.map_revision;
    row["observed_revision"] = receipt.identity.observed_revision;
    row["geometry_hash"] = receipt.identity.geometry_hash;
    row["config_digest"] = receipt.identity.config_digest;
    row["raw_points"] = observation.points_m.size();
    row["hit_keys"] = receipt.hit_keys;
    row["occupancy_changed_keys"] = receipt.occupancy_changed_keys;
    YAML::Node hits(YAML::NodeType::Sequence);
    if (receipt.status == "INTEGRATED") {
      for (std::size_t index=0; index<observation.points_m.size(); ++index) {
        const auto& point = observation.points_m[index];
        if (!finite(point)) continue;
        if (observation.lidar_xyz ? (point.x==0 && point.y==0 && point.z==0)
            : (point.z<depth_.min_m || point.z>depth_.max_m)) continue;
        const auto transformed = observation.uld_from_optical.apply(point);
        const auto cell = domain_->index_of(transformed);
        if (!cell || cell->z != 0 || !domain_->active(*cell)) continue;
        YAML::Node hit;
        hit["source_index"] = index;
        hit["cell"] = std::vector<int>{cell->x,cell->y,cell->z};
        hit["source_xyz"] = std::vector<double>{point.x,point.y,point.z};
        hit["container_xyz"] = std::vector<double>{transformed.x,transformed.y,transformed.z};
        hit["structure_terminal"] = !observation.structure_terminal.empty() && observation.structure_terminal[index];
        hits.push_back(hit);
      }
    }
    row["bottom_layer_endpoints"] = hits;
    if (hits.size()) {
      row["observation_sha256"] = observation_fingerprint(observation);
      const auto& tf = observation.uld_from_optical;
      row["rotation"] = std::vector<double>(tf.rotation.begin(),tf.rotation.end());
      row["translation"] = std::vector<double>{tf.translation.x,tf.translation.y,tf.translation.z};
      row["tf_stamp_ns"] = tf.stamp_ns;
    }
    row["selection_ms"] = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    YAML::Emitter encoded;
    encoded.SetDoublePrecision(17);
    encoded << row;
    const std::string raw = std::string("---\n") + encoded.c_str() + "\n";
    if (bytes_+raw.size()>limit_) { complete_=false; error_="BYTE_LIMIT"; return; }
    stream_.write(raw.data(),raw.size());
    stream_.flush();
    if (!stream_) { complete_=false; error_="WRITE_FAILED"; return; }
    bytes_+=raw.size(); ++records_;
    if (receipt.status=="INTEGRATED") ++integrated_;
    points_+=hits.size();
  } catch (const std::exception& error) {
    complete_=false; error_=error.what();
  }
}
void ObservationEvidence::close() {
  if (closed_) return;
  closed_=true;
  stream_.close();
  if (stream_.fail()) { complete_=false; error_="CLOSE_FAILED"; }
  YAML::Node summary;
  summary["schema"]="observer-bottom-layer-evidence-v1";
  summary["complete"]=complete_; summary["error"]=error_;
  summary["records"]=records_; summary["integrated"]=integrated_;
  summary["endpoints"]=points_; summary["bytes"]=bytes_; summary["byte_limit"]=limit_;
  summary["floor_z_container"]=domain_->descriptor().floor_z;
  summary["resolution_m"]=domain_->resolution();
  summary["scope"]="source endpoint provenance, not reflector identity or a full log-odds replay";
  std::ofstream out(directory_/"summary.yaml");
  out << summary << '\n';
  out.close();
  if (!out) throw Error("EVIDENCE_SUMMARY_WRITE_FAILED");
}
}  // namespace uld_occ_observer
