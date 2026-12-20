#include "common.hpp"
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <set>

static Options parse(int argc, char **argv) {
  std::map<std::string, std::string> args;
  for (int i = 1; i < argc; i += 2) {
    std::string k = argv[i];
    require(i + 1 < argc && std::set<std::string>{"--prior", "--mesh", "--input", "--output",
                                                  "--config", "--bag", "--prior-scale"}
                                .count(k),
            "invalid option: " + k);
    args[k] = argv[i + 1];
  }
  Options o;
  o.cfg = YAML::Node(YAML::NodeType::Map);
  o.prior = args["--prior"];
  o.input = args["--input"];
  o.out = args["--output"];
  o.mesh = args["--mesh"];
  o.bag = args["--bag"];
  require(!o.prior.empty() && !o.input.empty() && !o.out.empty(),
          "clean_map --prior MODEL.pcd --input SCAN.pcd --output NEW_DIR [--mesh MODEL.STL] "
          "[--config FILE] [--bag DIR] [--prior-scale SCALE]");
  if (args.count("--config"))
    o.cfg = YAML::LoadFile(args["--config"]);
  auto c = o.cfg;
  o.scale = args.count("--prior-scale") ? std::stod(args["--prior-scale"])
                                        : c["prior_scale"].as<double>(0);
  o.leaf = c["registration_leaf"].as<double>(.05);
  o.res = c["voxel"].as<double>(.03);
  o.local = c["local_size"].as<double>(.5);
  o.margin = c["boundary_margin"].as<double>(.10);
  o.min_tol = c["min_tolerance"].as<double>(.04);
  o.max_tol = c["max_tolerance"].as<double>(.10);
  o.far = c["candidate_distance"].as<double>(.15);
  o.cylinders = c["remove_cylinders"].as<bool>(false);
  require(o.scale >= 0 && o.leaf > 0 && o.res > 0 && o.local > 0 && o.margin >= 0 &&
              o.min_tol > 0 && o.min_tol <= o.max_tol && o.max_tol < o.far,
          "invalid distances");
  require(!fs::exists(o.out) || fs::is_empty(o.out),
          "output must be new or empty; inputs and previous results are never overwritten");
  fs::create_directories(o.out);
  return o;
}
static void preview(const Options &o, const Points &model, const Points &scan, const Pose &t,
                    const std::vector<Label> &labels) {
  V lo = V::Constant(1e9), hi = -lo;
  for (auto &p : model) {
    V v = t * p;
    lo = lo.cwiseMin(v);
    hi = hi.cwiseMax(v);
  }
  double scale = 780 / (hi - lo).head<2>().maxCoeff();
  cv::Mat im(880, 2460, CV_8UC3, cv::Scalar(30, 23, 17));
  auto pix = [&](V p) {
    return cv::Point(410 + int(scale * (p.x() - (lo.x() + hi.x()) * .5)),
                     460 - int(scale * (p.y() - (lo.y() + hi.y()) * .5)));
  };
  std::vector<float> heights(2 * 820 * 880, -1e8);
  for (size_t i = 0; i < scan.size(); ++i) {
    auto a = pix(scan[i]);
    if (!cv::Rect(0, 50, 820, 830).contains(a))
      continue;
    for (int j = 0; j < 2; ++j) {
      if (j && !labels.empty() && labels[i] >= Extra)
        continue;
      auto &h = heights[(a.y * 820 + a.x) * 2 + j];
      if (h >= scan[i].z())
        continue;
      h = scan[i].z();
      double v = std::clamp((h - lo.z()) / std::max(.2, hi.z() - lo.z()), 0., 1.);
      im.at<cv::Vec3b>(a.y, a.x + 820 * j) = {
          uint8_t(200 - 125 * v), uint8_t(110 + 120 * sin(v * 3)), uint8_t(43 + 210 * v)};
    }
    im.at<cv::Vec3b>(a.y, a.x + 1640) = {73, 63, 55};
  }
  for (auto &p : model) {
    auto a = pix(t * p);
    im.at<cv::Vec3b>(a.y, a.x + 1640) = {170, 155, 68};
  }
  for (int pass = 0; pass < 2; pass++)
    for (size_t i = 0; i < labels.size(); ++i) {
      if (labels[i] < Review || (labels[i] == Review) != (pass == 0))
        continue;
      auto a = pix(scan[i]);
      if (cv::Rect(0, 50, 820, 830).contains(a))
        im.at<cv::Vec3b>(a.y, a.x + 1640) = pass ? cv::Vec3b(76, 66, 255) : cv::Vec3b(40, 189, 248);
    }
  std::string titles[] = {"01   Survey",
                          labels.empty() ? "02   Survey (alignment rejected)" : "02   Retained",
                          "03   Prior / review (amber) / deleted (red)"};
  for (int j = 0; j < 3; j++)
    cv::putText(im, titles[j], {20 + j * 820, 32}, cv::FONT_HERSHEY_SIMPLEX, .72, {230, 235, 245},
                1, cv::LINE_AA);
  require(cv::imwrite((o.out / "preview.png").string(), im), "preview failed");
}
int main(int argc, char **argv) {
  try {
    auto start = std::chrono::steady_clock::now();
    auto o = parse(argc, argv);
    auto model = read_cloud(o.prior, false).pts;
    auto scan = read_cloud(o.input, true);
    if (!o.scale) {
      V lo = model[0], hi = lo;
      for (auto &p : model) {
        lo = lo.cwiseMin(p);
        hi = hi.cwiseMax(p);
      }
      o.scale = (hi - lo).maxCoeff() > 300 ? .001 : 1.;
    }
    for (auto &p : model)
      p *= o.scale;
    Json::Value r;
    r["input"] = int(scan.pts.size());
    r["prior"] = int(model.size());
    r["scale"] = o.scale;
    r["boundary_margin_m"] = o.margin;
    r["candidate_distance_m"] = o.far;
    r["voxel_m"] = o.res;
    r["registration_leaf_m"] = o.leaf;
    r["input_path"] = fs::absolute(o.input).string();
    r["prior_path"] = fs::absolute(o.prior).string();
    Pose t = register_maps(o, model, scan.pts, r["registration"]);
    Surface surface(o, model, r);
    YAML::Emitter y;
    y << YAML::BeginMap << YAML::Key << "prior_scale" << YAML::Value << o.scale << YAML::Key
      << "T_scan_from_prior_m" << YAML::Value << YAML::BeginSeq;
    for (int i = 0; i < 4; i++) {
      y << YAML::Flow << YAML::BeginSeq;
      for (int j = 0; j < 4; j++)
        y << t.matrix()(i, j);
      y << YAML::EndSeq;
    }
    y << YAML::EndSeq;
    surface.save(y);
    y << YAML::EndMap;
    std::ofstream(o.out / "alignment.yaml") << y.c_str() << "\n";
    write_prior(o.out / "prior_aligned.pcd", model, t);
    std::vector<Label> labels;
    bool accepted = r["registration"]["accepted"].asBool();
    if (accepted) {
      labels = clean(o, scan, t, surface, r);
      save_cloud(o, scan, labels, r);
    }
    preview(o, model, scan.pts, t, labels);
    r["seconds"] = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::ofstream(o.out / "report.json") << r << "\n";
    std::cout << r << std::endl;
    if (!accepted)
      std::cerr << "Alignment rejected. Inspect preview and supply initial_pose or pairs.\n";
    return accepted ? 0 : 2;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
