// 사각지대 고르기 시험: 실물 SLAM 지도(arena_slam.pgm)에서 스캔 자리를 바꿔 가며 blind_spot.hpp 결과를 본다.
//   blind_spot_test <arena_slam.pgm>   (실패가 하나라도 있으면 종료 코드 1)
#include <cstdio>
#include <fstream>
#include <string>

#include "recycle_solo/blind_spot.hpp"

namespace b = recycle_solo::blind;

static int failures = 0;
static void check(bool ok, const char * what)
{
  std::printf("%s %s\n", ok ? "[ok]  " : "[FAIL]", what);
  failures += !ok;
}

// arena_slam.yaml: resolution 0.02, origin (-2.269, -0.758), trinary (0 벽, 254 빈 곳, 205 모름)
static b::Grid load(const std::string & path)
{
  std::ifstream f(path, std::ios::binary);
  std::string magic;
  int w, h, maxv;
  f >> magic >> w >> h >> maxv;
  f.get();
  std::vector<unsigned char> px(w * h);
  f.read(reinterpret_cast<char *>(px.data()), px.size());
  b::Grid g;
  g.w = w; g.h = h; g.res = 0.02; g.ox = -2.269; g.oy = -0.758;
  g.data.resize(w * h);
  for (int v = 0; v < h; ++v) {
    for (int u = 0; u < w; ++u) {
      const unsigned char p = px[(h - 1 - v) * w + u];  // pgm 첫 줄 = 지도 위쪽
      g.data[v * w + u] = p < 50 ? 100 : (p > 250 ? 0 : -1);
    }
  }
  return g;
}

static void show(const b::Grid & g, const std::optional<b::Result> & r, const char * name)
{
  if (r) {
    std::printf("  %s: 못 본 덩어리 (%.2f, %.2f) %.2f m², 설 자리 (%.2f, %.2f) %.0f° 에서 %d/%d 칸 보임\n", name, r->cx, r->cy,
      r->cells * g.res * g.res, r->stand.x, r->stand.y, r->stand.yaw * 180 / M_PI, r->visible, r->cells);
  } else {
    std::printf("  %s: 갈 곳 없음\n", name);
  }
}

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "usage: blind_spot_test <arena_slam.pgm>\n");
    return 2;
  }
  const auto g = load(argv[1]);
  b::Params q;
  q.min_area = 0.02;
  const b::Pose start{-0.37, 0.93, 3.23};  // 실물 출발 자리 (lv3.sh START)

  // 1) 출발 자리에서 한 번 스캔: 사각지대가 있고, 설 자리는 벽에서 떨어져 있고 그 덩어리를 본다
  const auto r1 = b::find(g, {start}, start, q);
  show(g, r1, "출발 스캔 뒤");
  check(r1.has_value(), "출발 스캔만으로는 사각지대가 남음");
  if (r1) {
    const int u = static_cast<int>((r1->stand.x - g.ox) / g.res), v = static_cast<int>((r1->stand.y - g.oy) / g.res);
    check(!g.wall(u, v), "설 자리는 바닥");
    check(r1->visible > 0, "설 자리에서 덩어리가 보임");
    // 출발 스캔이 본 칸은 덩어리에 없어야 한다: 덩어리 가운데가 출발에서 보이면 안 됨 (가운데가 바닥일 때)
    const int cu = static_cast<int>((r1->cx - g.ox) / g.res), cv = static_cast<int>((r1->cy - g.oy) / g.res);
    check(g.wall(cu, cv) || !b::sees(g, start, cu, cv, q), "덩어리 가운데는 출발 스캔에서 안 보이던 곳");

    // 2) 그 자리에서 스캔하면 같은 덩어리는 다시 안 고른다
    const auto r2 = b::find(g, {start, r1->stand}, r1->stand, q);
    show(g, r2, "사각지대 스캔 뒤");
    check(!r2 || std::hypot(r2->cx - r1->cx, r2->cy - r1->cy) > 0.2 || r2->cells < r1->cells / 2,
      "사각지대에서 스캔하면 다른(또는 훨씬 작은) 덩어리");
  }

  // 3) 경기장 네 칸 가운데에서 360° 로 다 보면 갈 곳이 없다
  b::Params all = q;
  all.fov_half = M_PI;
  all.max_r = 3.0;
  all.min_r = 0.0;
  const std::vector<b::Pose> everywhere{{-0.60, 0.69, 0}, {-0.53, 0.13, 0}, {-1.54, 0.33, 0}, {-1.57, -0.21, 0},
    {-0.37, 0.93, 0}, {-1.10, 0.27, 0}};
  const auto r3 = b::find(g, everywhere, start, all);
  show(g, r3, "전부 본 뒤");
  check(!r3 || r3->cells * g.res * g.res < 0.1, "다 보면 큰 사각지대가 없음");

  std::printf("검사 실패 %d 개\n", failures);
  return failures ? 1 : 0;
}
