# RoundMap Offline Maps (`roundmap-offline-maps`)

为中国大陆及港澳台 34 个省级行政区自动构建的 **Zoom-14 矢量路网离线地图包（`.pcmap` / `PCMAP001`）**，供 **圆屏路网（1.75″ AMOLED 矢量路网与导航）** 离线加载使用。

## 下载地址（GitHub Releases）

- **最新省份清单 JSON**：
  `https://github.com/chenw0164-beep/roundmap-offline-maps/releases/latest/download/province-maps.json`
- **单省离线地图包**：
  `https://github.com/chenw0164-beep/roundmap-offline-maps/releases/download/<release>/<province_id>.pcmap`

## 文件格式说明（`PCMAP001`）

每个 `.pcmap` 文件均为只读小端二进制归档：

| 区域 | 偏移 | 结构 |
|---|---|---|
| Header | `0..15` (16 B) | ASCII `"PCMAP001"` (8 B) + `uint32 tileCount` + `uint32 zoom (14)` |
| Index Table | `16 .. 16 + 16*N` | 按 `key = (xyzX << 14) | xyzY` 升序排列的 `N` 条 16 字节记录：`uint32 key` + `uint32 length` + `uint64 offset` |
| Tile Data | `offset` 处 | 原始 MVT v2 `.pbf`（gzip 压缩，包含 `transportation` 与 `transportation_name` 图层） |

## 自动化构建与发布

本仓库通过 GitHub Actions（[.github/workflows/build-offline-maps.yml](.github/workflows/build-offline-maps.yml)）每月自动（或手动点击 `Run workflow`）执行：
1. 拉取 Geofabrik 公开的 `china-latest.osm.pbf` 与 `taiwan-latest.osm.pbf`；
2. 使用开源 [Planetiler](https://github.com/onthegomap/planetiler) 仅生成 `zoom=14` 的 `transportation`、`transportation_name` 矢量瓦片；
3. 按 34 个省级行政区多边形（含 ~5 km 边界缓冲防跨省断路）切分打包 `.pcmap` 并计算 `SHA-256`；
4. 自动发布为 `maps-YYYY-MM-DD` 最新 Release。

## 数据许可与致谢

- 地图数据来源于 © OpenStreetMap contributors（遵循 ODbL 协议），由 Geofabrik 免费提供区域提取包，经 Planetiler 生成 OpenMapTiles 兼容矢量瓦片。
