// MapLookahead::estimate_bucket 的 TI 快路径（lookahead.cpp 包含两次）：
// VTR_EXACT_TI_ROWS 为函数名，VTR_EXACT_TI_PROBE_COST<kRotated> 为取数内核
// （SSE2 的 TiTables::probe_cost 或 AVX2 的 ti_probe_cost_avx2，结果相同）。
//
// 常见情形与 ti_estimate 的对应分支逐项相同：无平移的 blocked_cost，普通
// 源端口的 Line 为 line(from, to)，名义第一跳为 line(from, 落点) +
// line(落点, to)（需要绕行候选时候选地址也在第一阶段算好并预取，取数后由
// combine_detours 加上 Line 与绕行罚项）。不规则第一跳（Block 改变了落点）
// 从已解析 Net 的落点出发、查表位移加名义位移，结果另加 Net 延时。同一桶
// 的 From 端口相同，第一跳线在桶开始时取出。其余行（同一实例、Net 不存在
// 或落在 To 的实例上、平移后超出平面、表中缺失）逐行交给 estimate_delay。
//
// 两个实例化：快变体只处理自有表（不带轮换）、无平移的普通桶；通用变体
// 另外处理带 lane 轮换的表、借用驱动端表并平移的到达端口 I_w 作 From
// （查表位移加表的平移，Line 为 line(from, to)，即 ti_estimate 的平移分支）
// 与到达子桶（To 是 I_w@X：归约到驱动端 Z_w@Y，Y = X − δ_w，line(Y, X)
// 在 combine_detours 之后另加，即 arrival_estimate 的名义分支）。

void MapLookahead::VTR_EXACT_TI_ROWS(const Architecture& architecture,
                                     std::size_t source, bool rotated,
                                     bool arrival,
                                     std::span<const RequestEndpoints> rows,
                                     TotalDelay* results,
                                     EstimateScratch& scratch) const {
    const std::size_t count = rows.size();
    const TiTables& tables = *ti_tables_;
    const auto from_node = [&architecture](const RequestEndpoints& request) {
        return Node{architecture.instance_at(request.from_x, request.from_y),
                    request.from_port};
    };
    constexpr std::size_t kBlock = EstimateScratch::kBlock;
    scratch.pending.resize(kBlock);
    scratch.detours.resize(kBlock);
    using Pending = EstimateScratch::Pending;
    Pending* const pending = scratch.pending.data();
    TiDetours* const detours = scratch.detours.data();
    const PortId from_port = rows[0].from_port;
    const TiProber prober = tables.prober(source);
    const std::uint8_t plane_rotation = prober.plane_rotation();
    const std::uint8_t offset_rotation = prober.offset_rotation();
    const std::uint16_t wire = exit_wire_[from_port];
    const int shift_x = wire == kNoForcedWire ? 0 : wire_dx_[wire];
    const int shift_y = wire == kNoForcedWire ? 0 : wire_dy_[wire];
    const std::uint64_t* const irregular =
        wire == kNoForcedWire ? nullptr : irregular_cells(wire);
    const auto irregular_at = [&](std::uint16_t x, std::uint16_t y) {
        if (irregular == nullptr) {
            return irregular_first_hop(x, y, wire);
        }
        const std::size_t cell =
            static_cast<std::size_t>(y) * Architecture::kGridWidth + x;
        return ((irregular[cell / 64U] >> (cell % 64U)) & 1U) != 0U;
    };
    // 预取 probe 将读的位置，记下取数要用的地址、Line 与标志。
    const auto store = [&]<bool kRotated>(Pending& entry, const TiProbe& probe,
                                          TotalDelay line,
                                          std::uint32_t flags) {
        TiTables::prefetch<kRotated>(probe);
        entry.record = probe.record;
        entry.values = probe.values;
        entry.target = probe.target;
        entry.line = line;
        entry.flags =
            flags | Pending::kFast | (probe.near ? Pending::kNear : 0U);
    };
    // 不规则第一跳：与 ti_estimate 的对应分支相同（只占约 0.6% 的行，Net
    // 的随机读取由乱序执行盖住）。
    const auto prepare_irregular = [&]<bool kRotated>(
                                       const RequestEndpoints& request,
                                       Pending& entry, TiDetours& candidates) {
        entry.flags = 0;
        GraphEdge net;
        if (!architecture.resolved_net(from_node(request), net) ||
            net.to.inst ==
                architecture.instance_at(request.to_x, request.to_y)) {
            return;
        }
        const std::uint16_t landing_x = architecture.x_of(net.to.inst);
        const std::uint16_t landing_y = architecture.y_of(net.to.inst);
        const int dx = static_cast<int>(request.to_x) -
                       static_cast<int>(landing_x) + shift_x;
        const int dy = static_cast<int>(request.to_y) -
                       static_cast<int>(landing_y) + shift_y;
        if (!TiProber::covers(dx, dy)) {
            return;
        }
        const TotalDelay line =
            prober.line(landing_x, landing_y, request.to_x, request.to_y);
        const TiProbe probe = prober.probe(request.to_port, dx, dy);
        if (prober.needs_detour(tables, landing_x, landing_y, request.to_x,
                                request.to_y)) {
            tables.detour_probes(source, request.to_port, landing_x, landing_y,
                                 request.to_x, request.to_y, shift_x, shift_y,
                                 candidates);
            for (std::size_t index = 0; index < candidates.count; ++index) {
                TiTables::prefetch(candidates.probes[index]);
            }
            store.template operator()<kRotated>(
                entry, probe, line,
                Pending::kDetour |
                    (std::uint32_t{net.delay} << Pending::kHopShift));
        } else {
            store.template operator()<kRotated>(entry, probe, net.delay + line,
                                                0U);
        }
    };
    // 借用驱动端表的到达端口 I_w 作 From 时查表位移另加的平移（其余为 0；
    // I_w 有 Arc 出边，wire 为 kNoForcedWire）。
    const int table_dx = tables.shift_x(source);
    const int table_dy = tables.shift_y(source);
    const bool shifted = table_dx != 0 || table_dy != 0;
    const ArrivalTarget* const arrival_targets = arrival_targets_.data();
    const std::uint64_t* const arrival_regular = arrival_regular_.data();
    const std::size_t arrival_words = arrival_words_;
    // 快变体：自有表、无平移、普通桶（kRotated 为假时取数与预取省掉 lane
    // 轮换的计算）。
    const auto prepare = [&]<bool kRotated>(const RequestEndpoints& request,
                                            Pending& entry,
                                            TiDetours& candidates) {
        if (request.from_x == request.to_x && request.from_y == request.to_y) {
            entry.flags = 0;
            return;
        }
        TotalDelay line;
        if (wire == kNoForcedWire) {
            line = prober.line(request.from_x, request.from_y, request.to_x,
                               request.to_y);
        } else {
            if (irregular_at(request.from_x, request.from_y)) {
                prepare_irregular.template operator()<kRotated>(request, entry,
                                                                candidates);
                return;
            }
            const auto landing_x = static_cast<std::uint16_t>(
                static_cast<int>(request.from_x) + shift_x);
            const auto landing_y = static_cast<std::uint16_t>(
                static_cast<int>(request.from_y) + shift_y);
            line =
                prober.line(request.from_x, request.from_y, landing_x,
                            landing_y) +
                prober.line(landing_x, landing_y, request.to_x, request.to_y);
        }
        const TiProbe probe = prober.probe(
            request.to_port,
            static_cast<int>(request.to_x) - static_cast<int>(request.from_x),
            static_cast<int>(request.to_y) - static_cast<int>(request.from_y));
        std::uint32_t flags = 0;
        if (prober.needs_detour(tables, request.from_x, request.from_y,
                                request.to_x, request.to_y)) {
            tables.detour_probes(source, request.to_port, request.from_x,
                                 request.from_y, request.to_x, request.to_y,
                                 candidates);
            for (std::size_t index = 0; index < candidates.count; ++index) {
                TiTables::prefetch(candidates.probes[index]);
            }
            flags = Pending::kDetour;
        }
        store.template operator()<kRotated>(entry, probe, line, flags);
    };
    // 通用变体：轮换、平移桶与到达子桶（桶常量分支）。
    const auto prepare_general = [&](const RequestEndpoints& request,
                                     Pending& entry, TiDetours& candidates) {
        entry.flags = 0;
        if (request.from_x == request.to_x && request.from_y == request.to_y) {
            return;
        }
        std::uint16_t to_x = request.to_x;
        std::uint16_t to_y = request.to_y;
        PortId to_port = request.to_port;
        // combine_detours 之后另加（无绕行时并进 line）：最后一段 Net。
        TotalDelay after = 0;
        if (arrival) {
            const ArrivalTarget& target = arrival_targets[to_port];
            const std::size_t cell =
                static_cast<std::size_t>(to_y) * Architecture::kGridWidth +
                to_x;
            if (((arrival_regular[std::size_t{target.group} * arrival_words +
                                  cell / 64U] >>
                  (cell % 64U)) &
                 1U) == 0U) {
                return;
            }
            const auto driver_x = static_cast<std::uint16_t>(to_x - target.dx);
            const auto driver_y = static_cast<std::uint16_t>(to_y - target.dy);
            if (request.from_x == driver_x && request.from_y == driver_y) {
                return;
            }
            after = prober.line(driver_x, driver_y, to_x, to_y);
            if (after > 0xFFFFU) {  // 放不进 flags 的高 16 位
                return;
            }
            to_x = driver_x;
            to_y = driver_y;
            to_port = target.driver;
        }
        const int dx = static_cast<int>(to_x) -
                       static_cast<int>(request.from_x) + table_dx;
        const int dy = static_cast<int>(to_y) -
                       static_cast<int>(request.from_y) + table_dy;
        TotalDelay line;
        if (wire == kNoForcedWire) {
            if (shifted && !TiProber::covers(dx, dy)) {
                return;
            }
            line = prober.line(request.from_x, request.from_y, to_x, to_y);
        } else {
            if (irregular_at(request.from_x, request.from_y)) {
                if (!arrival) {
                    prepare_irregular.template operator()<true>(request, entry,
                                                                candidates);
                }
                return;
            }
            const auto landing_x = static_cast<std::uint16_t>(
                static_cast<int>(request.from_x) + shift_x);
            const auto landing_y = static_cast<std::uint16_t>(
                static_cast<int>(request.from_y) + shift_y);
            line = prober.line(request.from_x, request.from_y, landing_x,
                               landing_y) +
                   prober.line(landing_x, landing_y, to_x, to_y);
        }
        const TiProbe probe = prober.probe(to_port, dx, dy);
        std::uint32_t flags = 0;
        if (prober.needs_detour(tables, request.from_x, request.from_y, to_x,
                                to_y)) {
            tables.detour_probes(source, to_port, request.from_x,
                                 request.from_y, to_x, to_y, table_dx, table_dy,
                                 candidates);
            for (std::size_t index = 0; index < candidates.count; ++index) {
                TiTables::prefetch(candidates.probes[index]);
            }
            flags = Pending::kDetour | (after << Pending::kHopShift);
        } else {
            line += after;
        }
        store.template operator()<true>(entry, probe, line, flags);
    };
    const auto run = [&]<bool kGeneral>() {
        constexpr bool kRotated = kGeneral;
        for (std::size_t begin = 0; begin < count; begin += kBlock) {
            const std::size_t size = std::min(kBlock, count - begin);
            // kPrefetchBlocks 个小批之后的行与结果（lookahead.cpp）。
            if (const std::size_t ahead = begin + kPrefetchBlocks * kBlock;
                ahead < count) {
                const std::size_t next = std::min(kBlock, count - ahead);
                prefetch_lines<false>(rows.data() + ahead,
                                      next * sizeof(RequestEndpoints));
                prefetch_lines<true>(results + ahead,
                                     next * sizeof(TotalDelay));
            }
            for (std::size_t index = 0; index < size; ++index) {
                if constexpr (kGeneral) {
                    prepare_general(rows[begin + index], pending[index],
                                    detours[index]);
                } else {
                    prepare.template operator()<false>(
                        rows[begin + index], pending[index], detours[index]);
                }
            }
            for (std::size_t index = 0; index < size; ++index) {
                const Pending& entry = pending[index];
                TotalDelay delay = TiTables::kUnreachable;
                if ((entry.flags & Pending::kFast) != 0U) {
                    const TiProbe probe{
                        .record = entry.record,
                        .values = entry.values,
                        .target = entry.target,
                        .plane_rotation = plane_rotation,
                        .offset_rotation = offset_rotation,
                        .near = (entry.flags & Pending::kNear) != 0U};
                    const TotalDelay body =
                        VTR_EXACT_TI_PROBE_COST<kRotated>(probe);
                    if (body != TiTables::kUnreachable) {
                        delay = (entry.flags & Pending::kDetour) != 0U
                                    ? TiTables::combine_detours(
                                          body, detours[index], entry.line) +
                                          (entry.flags >> Pending::kHopShift)
                                    : body + entry.line;
                    }
                }
                if (delay == TiTables::kUnreachable) {
                    delay = estimate_row(architecture, rows[begin + index]);
                }
                results[begin + index] = delay;
            }
        }
    };
    if (rotated || shifted || arrival) {
        run.template operator()<true>();
    } else {
        run.template operator()<false>();
    }
}
