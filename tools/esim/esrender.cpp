// Headless Engine Simulator renderer (built against ange-yaghi/engine-sim, MIT).
// Usage: esrender <main.mr> <schedule.txt> <out_prefix> [sim_frequency] [--cycle-var EFF SPEED] [--cycle-corr C A]
//                 [--seed N]
//   --cycle-var: cycle-to-cycle combustion variation, the relative std. deviation of each combustion's burning
//   efficiency and flame speed (engine-sim's own burning_efficiency_randomness fades out at high turbulence).
//   --cycle-corr: the correlation between the two draws (one shared "combustion quality") and the share of each
//   cylinder's last draw carried into its next cycle. --seed: the variation's random seed.
// Schedule lines: <seconds> <hold_rpm|free> <throttle 0..1> [ramp]
//   hold_rpm: dyno holds crank at that speed (ramped linearly from the previous
//   value when "ramp" is given); "free" releases the dyno; "kill" releases it with the
//   ignition off; "start" runs the starter motor with the dyno released (needed first: it sets the spin direction).
// Writes <out_prefix>.wav (float32 mono 44100, pre-leveler synth output), <out_prefix>.intake.wav (float32 stereo
// 44100 on the simulation's clock: left = air flowing in from the atmosphere through all intakes (mol/s), right =
// mean plenum pressure above 1 atm (Pa)), <out_prefix>.valves.wav (float32, 44100, 1 + 2 x cylinders channels: the
// crank's cycle angle (0..4 pi), then per cylinder its intake and exhaust valve lift (m)) and
// <out_prefix>.csv (per 1/120 s frame: time, rpm, hold_rpm, throttle, dyno torque (N m), crank cycle angle
// (0..4 pi) and audio samples written so far).
#include "engine-sim/include/engine.h"
#include "engine-sim/include/simulator.h"
#include "engine-sim/include/units.h"
#include "engine-sim/include/impulse_response.h"
#include "engine-sim/include/exhaust_system.h"
#include "engine-sim/include/ignition_module.h"
#include "engine-sim/include/crankshaft.h"
#include "engine-sim/include/cylinder_head.h"
#include "engine-sim/include/cylinder_bank.h"
#include "engine-sim/scripting/include/compiler.h"

#include <algorithm>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <iostream>

static bool readWav16(const std::string &path, std::vector<int16_t> &out) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::vector<char> d((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (d.size() < 12 || std::memcmp(d.data(), "RIFF", 4) || std::memcmp(d.data() + 8, "WAVE", 4)) return false;
    size_t p = 12; int channels = 1, bits = 16;
    while (p + 8 <= d.size()) {
        uint32_t sz; std::memcpy(&sz, d.data() + p + 4, 4);
        if (!std::memcmp(d.data() + p, "fmt ", 4)) {
            uint16_t ch, bps; std::memcpy(&ch, d.data() + p + 10, 2); std::memcpy(&bps, d.data() + p + 22, 2);
            channels = ch; bits = bps;
        } else if (!std::memcmp(d.data() + p, "data", 4)) {
            if (bits != 16) return false;
            size_t n = std::min<size_t>(sz, d.size() - p - 8) / 2 / channels;
            out.resize(n);
            for (size_t i = 0; i < n; ++i) std::memcpy(&out[i], d.data() + p + 8 + i * 2 * channels, 2);
            return true;
        }
        p += 8 + sz + (sz & 1);
    }
    return false;
}

static void writeWavF32(const std::string &path, const std::vector<float> &x, int sr, int channels = 1) {
    std::ofstream f(path, std::ios::binary);
    uint32_t dataBytes = (uint32_t)(x.size() * 4), riff = 36 + dataBytes, fmtSz = 16, rate = sr, br = sr * 4 * channels;
    uint16_t fmt = 3, ch = (uint16_t)channels, ba = (uint16_t)(4 * channels), bits = 32;
    f.write("RIFF", 4); f.write((char *)&riff, 4); f.write("WAVE", 4);
    f.write("fmt ", 4); f.write((char *)&fmtSz, 4); f.write((char *)&fmt, 2); f.write((char *)&ch, 2);
    f.write((char *)&rate, 4); f.write((char *)&br, 4); f.write((char *)&ba, 2); f.write((char *)&bits, 2);
    f.write("data", 4); f.write((char *)&dataBytes, 4); f.write((const char *)x.data(), dataBytes);
}

extern double es_cycle_efficiency_var, es_cycle_speed_var, es_cycle_corr, es_cycle_ar;   // combustion_chamber.cpp (patch)
extern unsigned es_cycle_seed;

struct Seg { double dur; bool free; bool start; bool kill; double rpm; double thr; bool ramp; };

int main(int argc, char **argv) {
    if (argc < 4) { std::cerr << "usage: esrender main.mr schedule.txt out_prefix [sim_freq] [--cycle-var EFF SPEED]\n"; return 2; }
    double simFreq = 0;
    for (int i = 4; i < argc; ++i) {
        if (std::string(argv[i]) == "--cycle-var" && i + 2 < argc) {
            es_cycle_efficiency_var = std::stod(argv[i + 1]); es_cycle_speed_var = std::stod(argv[i + 2]); i += 2;
        } else if (std::string(argv[i]) == "--cycle-corr" && i + 2 < argc) {
            es_cycle_corr = std::stod(argv[i + 1]); es_cycle_ar = std::stod(argv[i + 2]); i += 2;
        } else if (std::string(argv[i]) == "--seed" && i + 1 < argc) {
            es_cycle_seed = (unsigned)std::stoul(argv[i + 1]); i += 1;
        } else simFreq = std::stod(argv[i]);
    }
    std::vector<Seg> segs;
    {
        std::ifstream s(argv[2]); std::string line;
        while (std::getline(s, line)) {
            if (line.empty() || line[0] == '#') continue;
            std::istringstream ls(line); Seg g{}; std::string r, ramp;
            ls >> g.dur >> r >> g.thr >> ramp;
            g.start = (r == "start"); g.kill = (r == "kill"); g.free = (r == "free") || g.start || g.kill; g.rpm = g.free ? 0 : std::stod(r); g.ramp = (ramp == "ramp");
            segs.push_back(g);
        }
    }

    es_script::Compiler compiler;
    compiler.initialize();
    if (!compiler.compile(argv[1])) { std::cerr << "compile failed, see error_log.log\n"; return 1; }
    es_script::Compiler::Output out = compiler.execute();
    Engine *engine = out.engine; Vehicle *vehicle = out.vehicle; Transmission *transmission = out.transmission;
    if (!engine || !vehicle || !transmission) { std::cerr << "script produced no engine/vehicle/transmission\n"; return 1; }

    Simulator *sim = engine->createSimulator(vehicle, transmission);
    const double freq = simFreq > 0 ? simFreq : engine->getSimulationFrequency();
    sim->setSimulationFrequency(freq);
    Synthesizer &synth = sim->synthesizer();
    Synthesizer::AudioParameters ap = synth.getAudioParameters();
    ap.inputSampleNoise = (float)engine->getInitialJitter();
    ap.airNoise = (float)engine->getInitialNoise();
    ap.dF_F_mix = (float)engine->getInitialHighFrequencyGain();
    synth.setAudioParameters(ap);
    for (int i = 0; i < engine->getExhaustSystemCount(); ++i) {
        ImpulseResponse *ir = engine->getExhaustSystem(i)->getImpulseResponse();
        std::vector<int16_t> w;
        if (!readWav16(ir->getFilename(), w)) { std::cerr << "cannot read IR " << ir->getFilename() << "\n"; return 1; }
        synth.initializeImpulseResponse(w.data(), (unsigned)w.size(), ir->getVolume(), i);
    }
    std::vector<float> raw;
    synth.m_rawCapture = &raw;
    engine->getIgnitionModule()->m_enabled = true;
    sim->m_dyno.m_enabled = true;
    sim->m_dyno.m_hold = true;

    std::ofstream csv(std::string(argv[3]) + ".csv");
    csv.precision(10);
    csv << "t,rpm,hold_rpm,throttle,dyno_torque,cycle_angle,audio_n\n";
    const double dt = 1.0 / 120.0;
    double t = 0, segStart = 0, prevRpm = segs.empty() ? 0 : segs[0].rpm, speedSetting = 0;
    std::vector<int16_t> scratch(48000);
    std::vector<float> intake;
    double simT = 0, prevFlow = 0, prevPress = 0; long long inK = 0;
    // valves: per cylinder (bank by bank) intake and exhaust lift, resampled like the intake
    std::vector<std::pair<CylinderHead *, int>> cyls;
    for (int b = 0; b < engine->getCylinderBankCount(); ++b)
        for (int j = 0; j < engine->getCylinderBank(b)->getCylinderCount(); ++j) cyls.push_back({engine->getHead(b), j});
    const int vch = 1 + 2 * (int)cyls.size();
    std::vector<float> valves;
    std::vector<double> prevLift(vch, 0.0), lift(vch, 0.0);
    for (size_t k = 0; k < segs.size(); ++k) {
        const Seg &g = segs[k];
        double segT = 0;
        while (segT < g.dur) {
            const double f = g.dur > 0 ? segT / g.dur : 1;
            const double hold = g.ramp ? prevRpm + (g.rpm - prevRpm) * f : g.rpm;
            sim->m_dyno.m_enabled = !g.free;
            sim->m_starterMotor.m_enabled = g.start;
            engine->getIgnitionModule()->m_enabled = !g.kill;
            sim->m_dyno.m_rotationSpeed = units::rpm(hold);
            speedSetting = g.thr * 0.5 + 0.5 * speedSetting;  // same smoothing as the app
            engine->setSpeedControl(speedSetting);
            sim->startFrame(dt);
            int steps = 0;
            while (sim->simulateStep()) {
                ++steps;
                // intake: inflow from the atmosphere and plenum pressure after this step, resampled to 44100 Hz
                double flow = 0, press = 0;
                for (int i = 0; i < engine->getIntakeCount(); ++i) {
                    flow += engine->getIntake(i)->m_flow;
                    press += engine->getIntake(i)->m_system.pressure() - units::pressure(1.0, units::atm);
                }
                flow /= sim->getTimestep();
                press /= std::max(1, engine->getIntakeCount());
                const double ts = simT + sim->getTimestep();
                lift[0] = engine->getOutputCrankshaft()->getCycleAngle();
                for (size_t c = 0; c < cyls.size(); ++c) {
                    lift[1 + 2 * c] = cyls[c].first->intakeValveLift(cyls[c].second);
                    lift[2 + 2 * c] = cyls[c].first->exhaustValveLift(cyls[c].second);
                }
                while (inK / 44100.0 <= ts) {
                    const double a = (inK / 44100.0 - simT) / (ts - simT);
                    intake.push_back((float)(prevFlow + a * (flow - prevFlow)));
                    intake.push_back((float)(prevPress + a * (press - prevPress)));
                    valves.push_back((float)lift[0]);     // the angle: this step's (it wraps)
                    for (int c = 1; c < vch; ++c) valves.push_back((float)(prevLift[c] + a * (lift[c] - prevLift[c])));
                    ++inK;
                }
                simT = ts; prevFlow = flow; prevPress = press; prevLift = lift;
            }
            sim->endFrame();
            if (synth.m_inputChannels[0].data.size() > 0) synth.renderAudio();
            sim->readAudioOutput((int)scratch.size(), scratch.data());  // discard int16 copy
            const double stepT = steps * sim->getTimestep();
            t += stepT; segT += stepT;
            csv << t << "," << engine->getRpm() << "," << (g.free ? 0.0 : hold) << "," << speedSetting << ","
                << sim->getFilteredDynoTorque() << "," << engine->getOutputCrankshaft()->getCycleAngle() << "," << raw.size() << "\n";
        }
        if (!g.free) prevRpm = g.rpm; else prevRpm = engine->getRpm();
    }
    writeWavF32(std::string(argv[3]) + ".wav", raw, 44100);
    writeWavF32(std::string(argv[3]) + ".intake.wav", intake, 44100, 2);
    writeWavF32(std::string(argv[3]) + ".valves.wav", valves, 44100, vch);
    std::cerr << "rendered " << raw.size() / 44100.0 << " s audio, " << t << " s sim\n";
    synth.m_rawCapture = nullptr;
    return 0;
}
