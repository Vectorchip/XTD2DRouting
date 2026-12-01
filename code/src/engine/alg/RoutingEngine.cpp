#include "RoutingEngine.h"
#include <iostream>

#include "Heuristics.h"
#include "ILPSolver.h"
#include "SegmentGenerator.h"
#include "SimpleDatabase.h"

RoutingEngine::RoutingEngine(SimpleDatabase *db_ptr,
                             const SolverOptions &options)
    : m_db(db_ptr), m_options(options) {
  if (m_db == nullptr) {
    // Allocate an internal database instance when none is supplied.
    m_owned_db = std::make_unique<SimpleDatabase>();
    m_db = m_owned_db.get();
  }
  std::cout << "[RoutingEngine] RoutingEngine initialized with database."
            << std::endl;
}

RoutingEngine::~RoutingEngine() {
  std::cout << "[Engine] RoutingEngine destroyed." << std::endl;
}

bool RoutingEngine::run() {
  std::cout << "\n=============================================" << std::endl;
  std::cout << "==   Routing Engine Execution Started      ==" << std::endl;
  std::cout << "=============================================" << std::endl;

  if (!stage_load_data())
    return false;
  if (!stage_heuristic_analysis())
    return false;
  if (!stage_ilp_solving())
    return false;
  if (!stage_segment_generation())
    return false;
  if (!stage_finalize_and_writeback())
    return false;

  std::cout << "\nRouting Engine execution finished successfully." << std::endl;
  return true;
}

bool RoutingEngine::stage_load_data() {
  std::cout << "\n--- STAGE 1: Loading Data ---" << std::endl;

  if (!m_db->loadDataFromDBBase()) {
    std::cerr << "[ERROR] Failed to load data from the main database base."
              << std::endl;
    return false;
  }
  m_db->printSummary();
  return true;
}

bool RoutingEngine::stage_heuristic_analysis() {
  std::cout << "\n--- STAGE 2: Heuristic Analysis ---" << std::endl;
  // Create and run heuristic preanalysis module.
  m_heuristics = std::make_unique<Heuristics>(*m_db, m_options);
  if (!m_heuristics->run()) {
    std::cerr << "[ERROR] Heuristic analysis stage failed." << std::endl;
    return false;
  }
  return true;
}

bool RoutingEngine::stage_ilp_solving() {
  std::cout << "\n--- STAGE 3: ILP Solving ---" << std::endl;
  m_solver = std::make_unique<ILPSolver>(*m_db, *m_heuristics, m_options);
  if (!m_solver->solve()) {
    std::cerr << "[ERROR] ILP solving stage failed." << std::endl;
    return false;
  }
  return true;
}

bool RoutingEngine::stage_segment_generation() {
  std::cout << "\n--- STAGE 4: Segment Generation ---" << std::endl;

  if (!m_solver) {
    std::cerr << "[ERROR] ILP solver not available for segment generation."
              << std::endl;
    return false;
  }

  // Create SegmentGenerator instance.
  m_segment_generator = std::make_unique<SegmentGenerator>(
      *m_db, *m_solver, *m_heuristics, m_options);

  // Run coordinate optimization and detailed segment generation.
  if (!m_segment_generator->generateSegments()) {
    std::cerr << "[ERROR] Segment generation failed." << std::endl;
    return false;
  }

  // Convert generated segments into the final routing solution format.
  auto &solution = const_cast<RoutingSolution &>(m_solver->getSolution());
  if (!m_segment_generator->convertToFinalSolution(solution)) {
    std::cerr << "[ERROR] Failed to convert segment solution to final format."
              << std::endl;
    return false;
  }
  // Attach final solution to database for subsequent write-back.
  m_db->setFinalSolution(&solution);

  std::cout << "[RoutingEngine] Segment generation completed successfully."
            << std::endl;
  return true;
}

bool RoutingEngine::stage_finalize_and_writeback() {
  std::cout << "\n--- STAGE 5: Finalizing and Writing Back ---" << std::endl;
  if (!m_db->writeDataToDBBase()) {
    std::cerr << "[ERROR] Failed to write data back to the main database base."
              << std::endl;
    return false;
  }
  return true;
}

void RoutingEngine::setCGRDesign(void *design) {
  m_db->setCGRDesign(design);
}

void RoutingEngine::setTargetMpair(void *mpair) {
  m_db->setTargetMpair(mpair);
}

void RoutingEngine::setNativeDB(d2d::db::DesignDB *native_db) {
  m_db->setNativeDB(native_db);
}

std::unique_ptr<RoutingEngine>
RoutingEngine::createForRouter(void *design, d2d::db::DesignDB *native_db,
                               const SolverOptions &options) {
  auto engine = std::make_unique<RoutingEngine>(nullptr, options);
  engine->setCGRDesign(design);
  engine->setNativeDB(native_db);
  return engine;
}
