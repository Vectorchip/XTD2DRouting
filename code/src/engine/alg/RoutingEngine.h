#ifndef ROUTING_ENGINE_H
#define ROUTING_ENGINE_H

#include "SimpleDatabase.h"
#include <memory>

// Forward declarations to reduce header coupling
class Heuristics;
class ILPSolver;
class SegmentGenerator;

/**
 * @class RoutingEngine
 * @brief Top-level controller for the per-module-pair routing pipeline.
 *
 * Orchestrates data loading, heuristic preanalysis, Phase 1 global ILP solving,
 * Phase 2/3 coordinate optimization and detailed segment generation, and
 * write-back to the native physical design database.
 */
class RoutingEngine {
public:
  /**
   * @brief Constructor.
   * @param db_ptr Optional external database pointer; creates an owned instance if null.
   * @param options Solver configuration options.
   */
  explicit RoutingEngine(SimpleDatabase *db_ptr = nullptr,
                         const SolverOptions &options = SolverOptions());

  /**
   * @brief Destructor.
   */
  ~RoutingEngine();

  /**
   * @brief Execute the complete routing pipeline.
   * @return True if all stages succeed; false otherwise.
   */
  bool run();

  void setCGRDesign(void *design);
  void setTargetMpair(void *mpair);
  void setNativeDB(d2d::db::DesignDB *native_db);

  static std::unique_ptr<RoutingEngine>
  createForRouter(void *design, d2d::db::DesignDB *native_db,
                  const SolverOptions &options = SolverOptions());

private:
  // Non-owning pointer to active database (either injected or owned).
  SimpleDatabase *m_db;
  // Owned database instance when no external pointer is provided.
  std::unique_ptr<SimpleDatabase> m_owned_db;

  // Core algorithm modules.
  std::unique_ptr<Heuristics> m_heuristics;
  std::unique_ptr<ILPSolver> m_solver;
  std::unique_ptr<class SegmentGenerator> m_segment_generator;

  // Solver configuration options.
  SolverOptions m_options;

  // Pipeline stages.
  bool stage_load_data();
  bool stage_heuristic_analysis();
  bool stage_ilp_solving();
  bool stage_segment_generation();
  bool stage_finalize_and_writeback();
};

#endif // ROUTING_ENGINE_H
