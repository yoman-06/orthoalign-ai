// M4 - replay : geometrie des consignes (toujours compilee), test GL, raffinement M3T (si kit present).
// Hors ligne : n'envoie jamais de commande moteur. Unites : m et rad. Matrices 4x4 en lignes.
//   replay --geometry --candidates runs/<id>/candidates.json [--sim]
//   replay --check-gl
//   refine input.json output.json (exécutable séparé)
// Codes retour : 0 ok, 2 usage, 3 composant indisponible (GL / M3T), 4 donnee reelle manquante.
#include <Eigen/Dense>
#include <opencv2/core.hpp>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using Mat4 = Eigen::Matrix4d;

static Mat4 Tx(double x) { Mat4 T = Mat4::Identity(); T(0, 3) = x; return T; }
static Mat4 Rx(double a) {
  Mat4 T = Mat4::Identity();
  T.block<3, 3>(0, 0) = Eigen::AngleAxisd(a, Eigen::Vector3d::UnitX()).toRotationMatrix();
  return T;
}
static Mat4 inv(const Mat4& T) {
  Mat4 o = Mat4::Identity();
  o.block<3, 3>(0, 0) = T.block<3, 3>(0, 0).transpose();
  o.block<3, 1>(0, 3) = -T.block<3, 3>(0, 0).transpose() * T.block<3, 1>(0, 3);
  return o;
}
// Validation SE(3) : dernier rang, orthonormalite, determinant +1.
static bool validSE3(const Mat4& T, double tol = 1e-6) {
  if (!T.allFinite()) return false;
  if ((T.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() > 1e-12) return false;
  Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  return (R.transpose() * R - Eigen::Matrix3d::Identity()).norm() < tol && std::abs(R.determinant() - 1) < tol;
}
static Eigen::Vector3d logSO3(const Eigen::Matrix3d& R) {
  Eigen::AngleAxisd aa(R);
  return aa.angle() * aa.axis();
}
static Mat4 readMat4(const cv::FileNode& n) {
  Mat4 T = Mat4::Zero();
  int i = 0;
  for (auto r = n.begin(); r != n.end() && i < 4; ++r, ++i) {
    int j = 0;
    for (auto c = (*r).begin(); c != (*r).end() && j < 4; ++c, ++j) T(i, j) = (double)*c;
  }
  return T;
}
static void printMat(std::ostream& o, const Mat4& T) {
  o << "[";
  for (int i = 0; i < 4; ++i) {
    o << (i ? "," : "") << "[";
    for (int j = 0; j < 4; ++j) o << (j ? "," : "") << T(i, j);
    o << "]";
  }
  o << "]";
}

// FIXTURE SIM identique a control/targets.py (jamais une mesure) : Gc = Tx(0.164500001 + 0.001*classe),
// M2 = Tx(0.002) Rx(r2). Les valeurs reelles (golden/mounts null) sont EXIGEES hors --sim.
static int runGeometry(const std::string& path, bool sim) {
  if (!sim) {
    std::cerr << "REFUS: Gc reel et M2 reel (config/golden.yaml, mounts.yaml) = null : utiliser --sim pour la fixture\n";
    return 4;
  }
  cv::FileStorage fs(path, cv::FileStorage::READ | cv::FileStorage::FORMAT_JSON);
  if (!fs.isOpened()) { std::cerr << "REFUS: " << path << " illisible\n"; return 2; }
  int cls = (int)fs["class_id"];
  Mat4 Gc = Tx(0.164500001 + 0.001 * cls);
  std::cout << std::setprecision(17) << "{\"class_id\":" << cls << ",\"hypotheses\":[";
  bool first = true;
  for (auto h : fs["hypotheses"]) {
    Mat4 A = readMat4(h["B_T_F1"]), D = readMat4(h["B_T_F2"]);
    if (!validSE3(A) || !validSE3(D)) { std::cerr << "REFUS: SE(3) invalide\n"; return 2; }
    double r1 = (double)h["mount_deg"][0] * M_PI / 180.0, r2 = (double)h["mount_deg"][1] * M_PI / 180.0;
    Mat4 M2 = Tx(0.002) * Rx(r2);
    Mat4 E = inv(inv(A) * D) * Gc;
    Mat4 Pn = D * inv(M2), Ps = A * Gc * inv(M2);
    Mat4 pince1 = A * Rx(-r1), pince2 = D * inv(M2);
    Eigen::Vector3d dt = Ps.block<3, 1>(0, 3) - Pn.block<3, 1>(0, 3);
    Eigen::Matrix3d dR = Ps.block<3, 3>(0, 0) * Pn.block<3, 3>(0, 0).transpose();
    std::cout << (first ? "" : ",") << "{\"E\":"; printMat(std::cout, E);
    std::cout << ",\"B_T_P\":"; printMat(std::cout, Pn);
    std::cout << ",\"B_T_P_star\":"; printMat(std::cout, Ps);
    std::cout << ",\"B_T_pince1\":"; printMat(std::cout, pince1);
    std::cout << ",\"B_T_pince2\":"; printMat(std::cout, pince2);
    Eigen::Vector3d lg = logSO3(E.block<3, 3>(0, 0));
    std::cout << ",\"delta_t_B_m\":[" << dt(0) << "," << dt(1) << "," << dt(2) << "],\"log_so3_E_rad\":[" << lg(0)
              << "," << lg(1) << "," << lg(2) << "],\"delta_R_det\":" << dR.determinant() << "}";
    first = false;
  }
  std::cout << "]}\n";
  return 0;
}

#ifdef M4_WITH_GL
#include <GL/glew.h>
#include <GLFW/glfw3.h>
// Contexte GL + rendu de profondeur dans un FBO + relecture : indispensable avant M3T.
static int checkGL() {
  if (!glfwInit()) { std::cerr << "GL: glfwInit a echoue (pas d'affichage/EGL ?)\n"; return 3; }
  glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  GLFWwindow* w = glfwCreateWindow(64, 64, "m4", nullptr, nullptr);
  if (!w) { std::cerr << "GL: creation du contexte impossible\n"; glfwTerminate(); return 3; }
  glfwMakeContextCurrent(w);
  glewExperimental = GL_TRUE;
  if (glewInit() != GLEW_OK) { std::cerr << "GL: glewInit a echoue\n"; return 3; }
  glGetError();
  GLuint fbo, tex;
  glGenFramebuffers(1, &fbo); glBindFramebuffer(GL_FRAMEBUFFER, fbo);
  glGenTextures(1, &tex); glBindTexture(GL_TEXTURE_2D, tex);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, 64, 64, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, tex, 0);
  glDrawBuffer(GL_NONE); glReadBuffer(GL_NONE);
  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) { std::cerr << "GL: FBO profondeur incomplet\n"; return 3; }
  glViewport(0, 0, 64, 64); glEnable(GL_DEPTH_TEST); glDepthFunc(GL_LESS); glClearDepth(1.0); glClear(GL_DEPTH_BUFFER_BIT);
  // Un triangle plein ecran a z=0 (NDC) => profondeur 0.5 attendue apres transformation viewport.
  const char* vs = "#version 330\nvoid main(){vec2 p[3]=vec2[3](vec2(-1,-1),vec2(3,-1),vec2(-1,3));gl_Position=vec4(p[gl_VertexID],0.0,1.0);}";
  const char* fsrc = "#version 330\nvoid main(){}";
  auto mk = [](GLenum t, const char* s) { GLuint id = glCreateShader(t); glShaderSource(id, 1, &s, nullptr); glCompileShader(id); return id; };
  GLuint prog = glCreateProgram(); glAttachShader(prog, mk(GL_VERTEX_SHADER, vs)); glAttachShader(prog, mk(GL_FRAGMENT_SHADER, fsrc));
  glLinkProgram(prog); GLint ok = 0; glGetProgramiv(prog, GL_LINK_STATUS, &ok);
  if (!ok) { std::cerr << "GL: programme non lie\n"; return 3; }
  GLuint vao; glGenVertexArrays(1, &vao); glBindVertexArray(vao); glUseProgram(prog); glDrawArrays(GL_TRIANGLES, 0, 3);
  std::vector<float> d(64 * 64);
  glBindTexture(GL_TEXTURE_2D, tex); glGetTexImage(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT, GL_FLOAT, d.data());
  float lo = *std::min_element(d.begin(), d.end()), hi = *std::max_element(d.begin(), d.end());
  std::cout << "{\"gl_renderer\":\"" << glGetString(GL_RENDERER) << "\",\"gl_version\":\"" << glGetString(GL_VERSION)
            << "\",\"depth_min\":" << lo << ",\"depth_max\":" << hi << ",\"depth_readback_ok\":"
            << ((std::abs(lo - 0.5f) < 1e-3f && std::abs(hi - 0.5f) < 1e-3f) ? "true" : "false") << "}\n";
  glfwDestroyWindow(w); glfwTerminate();
  return (std::abs(lo - 0.5f) < 1e-3f && std::abs(hi - 0.5f) < 1e-3f) ? 0 : 3;
}
#else
static int checkGL() { std::cerr << "GL: non compile (GLFW/GLEW absents)\n"; return 3; }
#endif

int main(int argc, char** argv) {
  std::vector<std::string> a(argv + 1, argv + argc);
  auto has = [&](const std::string& k) { for (auto& s : a) if (s == k) return true; return false; };
  auto val = [&](const std::string& k) { for (size_t i = 0; i + 1 < a.size(); ++i) if (a[i] == k) return a[i + 1]; return std::string(); };
  if (has("--geometry")) return runGeometry(val("--candidates"), has("--sim"));
  if (has("--check-gl")) return checkGL();
  std::cerr << "usage: replay --geometry --candidates F [--sim] | --check-gl. Raffinement: build/refine" << std::endl;
  return has("--refine") ? 3 : 2;
}
