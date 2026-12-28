# Comprehensive A2G Framework Guidelines Summary

**Created**: 2025-08-13 11:50:00 UTC  
**Task ID**: Guidelines Study  
**Document Type**: Comprehensive Analysis Report  

## Executive Summary

This comprehensive summary covers the complete AI Agent Guidelines (A2G) framework for the Dockerized-NorLab project application (DNA). The A2G framework provides a sophisticated, hierarchical guideline system designed to enable effective AI agent operations across development, testing, documentation, and deployment tasks. The framework emphasizes compliance, structured workflows, comprehensive testing methodologies, and clear escalation procedures.

**Key Framework Characteristics:**
- 📋 **Hierarchical Guidelines Structure**: 6-level priority system from AI operator instructions down to general guidelines
- 🔧 **Dual Workflow Modes**: Supervised (requires oversight) vs Autonomous (independent operations)
- 🧪 **Comprehensive Testing Framework**: TDD, Integration, and M-TDD workflow options
- 🚨 **Tiered Validation System**: Quick (18 items), Standard (56 items), Comprehensive (108 items)
- ⚡ **Automatic Activation**: Context-sensitive guideline activation based on files, directories, and tasks

---

## 🏛️ FRAMEWORK ARCHITECTURE

### Prime Directive
**"Always comply with guidelines and instructions"** - This is the fundamental rule governing all AI agent operations within the DNA project.

### Guidelines Hierarchy (Priority Order)
1. **AI Operator Instructions** (Highest) - Direct prompts or terminal commands
2. **Repository Guidelines** - `.junie/guidelines.md`
3. **A2G Consumer Config** - `.junie/a2g_config.yml`
4. **A2G Framework Guidelines** - `guidelines.a2g_framework.md`
5. **Specialized Guidelines** - Technology-specific guidelines
6. **General Guidelines** (Lowest) - `guidelines.a2g_general.md`

### Current Project Configuration
- **Super Project**: dockerized-norlab-project
- **Workflow Mode**: Supervised (requires AI operator oversight)
- **Protected Branches**: dev (bleeding-edge), main (release)
- **Activated Specialized Guidelines**: All 5 (markdown, n2st, nbs, python, shell_script)

---

## 🎯 CORE OPERATIONAL GUIDELINES

### Workflow Modes

#### Supervised Mode (Current Configuration)
- ✅ **Permitted**: `git add` for implementation files (source code, tests, config)
- ❌ **Prohibited**: `git add` for AI artifacts, `git commit`, `git push`
- 🔍 **Requirements**: All changes require explicit AI operator review and approval
- 📝 **Documentation**: Must create comprehensive change summaries for handoff

#### Autonomous Mode
- ✅ **Permitted**: Full git operations (`git add`, `git commit`, `git push`)
- 🔧 **Requirements**: Git write privileges under AI agent username
- 📋 **Standards**: Must follow Conventional Commits specification
- 📊 **Documentation**: Must document all git operations performed

### Branch Management
```yaml
# Standard Branch Naming Convention
ai-agent-supervised/[task-id]-[brief-description]  # Supervised mode
ai-agent-autonomous/[task-id]-[brief-description]  # Autonomous mode

# Examples
ai-agent-supervised/A2G-001-framework-assessment
ai-agent-autonomous/A2G-002-performance-optimization
```

---

## 📁 ARTIFACT MANAGEMENT SYSTEM

### Directory Structure
```
.junie/ai_artifact/
├── logs/           # Runtime logs and outputs
├── plans/          # Planning documents  
├── reports/        # Reports, analysis, summaries
└── tmp/            # Temporary files and backups
```

### File Naming Conventions
| Document Type | Format | Example |
|---------------|--------|---------|
| **Reports** | `[task-type]_[description]_report_YYYYMMDD.md` | `a2g_assessment_report_20241214.md` |
| **Plans** | `[task-type]_[description]_plan_YYYYMMDD.md` | `framework_improvement_plan_20241214.md` |
| **Logs** | `[process]_log_YYYYMMDD-HHMMSS.txt` | `error_log_20241214-143022.txt` |
| **Temporary** | `temp_[purpose]_YYYYMMDD-HHMMSS.[ext]` | `temp_test_runner_20241214-143022.py` |

### File Placement Decision Tree
1. **Is this file temporary** (one-time use, debugging)? → `.junie/ai_artifact/tmp/`
2. **Is this file a permanent report/analysis**? → `.junie/ai_artifact/reports/`
3. **Is this file a plan**? → `.junie/ai_artifact/plans/`
4. **Is this file a log**? → `.junie/ai_artifact/logs/`
5. **Is this file implementation-related**? → Appropriate project directory

---

## 🧪 COMPREHENSIVE TESTING FRAMEWORK

### Testing Workflow Options

#### 1. TDD Workflow (Unit Tests Only)
- **Red Phase**: Tests fail initially
- **Green Phase**: Minimal source code makes tests pass
- **Refactor Phase**: Code improved while maintaining test success
- **Application**: Tasks requiring only unit tests

#### 2. Integration-Test Workflow (Integration Tests Only)  
- **Red Phase**: Integration tests fail initially
- **Green Phase**: Source code makes integration tests pass
- **Refactor Phase**: Tests and source code improved
- **Application**: Tasks requiring only integration tests

#### 3. M-TDD Workflow (Default - Combined)
- **Pre-analysis Phase**: Inspect existing code for obvious errors
- **Unit Test Phase**: Complete TDD workflow for all unit cases
- **Integration Test Phase**: Complete integration workflow after unit tests pass
- **Validation Phase**: Run all tests to ensure components work together
- **Application**: Tasks requiring both unit and integration tests

### Universal Test Execution Protocol
1. **Pre-execution**: Validate test environment and dependencies
2. **Unit Tests**: Execute all unit tests first
3. **Unit Validation**: All unit tests must pass before proceeding
4. **Integration Tests**: Execute only after unit test success
5. **Integration Validation**: Fix and re-run full suite if failures occur
6. **Final Validation**: All tests must pass before task completion

### Mocking Authorization Matrix
| Component Type | Supervised Mode | Autonomous Mode | Authorization Required |
|----------------|-----------------|-----------------|----------------------|
| Test Subject | ❌ Never | ❌ Never | N/A |
| Core Business Logic | ❌ Never | ❌ Never | N/A |
| External Dependencies | ✅ Always | ✅ Always | No |
| System Resources | ✅ Always | ✅ Always | No |
| Language Built-ins | ✅ With approval | ❌ Never | Yes (supervised only) |

---

## 🔧 SPECIALIZED TECHNOLOGY GUIDELINES

### Shell Script Guidelines
- **Style Guide**: Follow Google Shell Style Guide
- **File Extensions**: Prefer `.bash` over `.sh`
- **Compatibility**: Cross-platform (macOS/Ubuntu)
- **Control Flow**: Use `[[ … ]]` instead of `[ … ]`
- **Testing**: Use temporary directories, mock docker/git commands
- **Execution**: Use `bash <script-name>.bash`, don't set executable mode

### Python Guidelines  
- **Style Guide**: Follow Google Python Style Guide
- **Testing Framework**: pytest with specific naming conventions
- **File Structure**: `test_*.py` for files, `Test*` for classes
- **Execution**: `python -m pytest` from project root
- **Documentation**: reStructuredText format, no type annotations in docstrings

### Markdown Guidelines
- **Style Guide**: Follow Google Markdown Style Guide  
- **Nested Code Fences**: Use incremental backtick counts (4 for outer, 3 for inner)
- **Activation**: Automatic for .md files or documentation tasks

### N2ST (Norlab Shell Script Tools) Guidelines
- **Environment**: Use `N2ST_PATH` for resource location
- **Testing**: Use .bats files in `tests/tests_bats/` directory
- **Execution**: Via `bash ./tests/run_bats_core_test_in_n2st.bash`
- **Mocking**: Avoid mocking N2ST functions except prompt utilities
- **Helpers**: Use bats-file, bats-assert, bats-support libraries

### NBS (Norlab Build System) Guidelines
- **Environment**: Use `NBS_PATH` for resource location
- **Integration Tests**: Place in `tests_dryrun_and_tests_scripts/`
- **Execution**: Use `bash run_all_dryrun_and_tests_scripts.bash`
- **Test Categories**: Dryrun (--dry-run flags) vs Test (other integration cases)

---

## 🚨 ERROR HANDLING & ESCALATION

### Error Categorization System
| Error Type | Priority | Response Time | Retry Policy | Examples |
|------------|----------|---------------|--------------|----------|
| 🚨 **System** | Critical | 0 minutes | No retries | System crashes, hardware failures |
| ⚙️ **Configuration** | High | 3-6 minutes | Apply retry cycle | Missing dependencies, incorrect paths |
| 📋 **Guideline** | High | 5-10 minutes | No retries | Conflicting instructions, unclear requirements |
| 🎯 **Complex Task** | Medium | 30-60 minutes | No retries | Architectural choices, implementation strategies |
| ❓ **Unknown** | Critical | 0 minutes | No retries | Unrecognized error patterns |

### Retry Cycle Protocol
- **Retry Attempts**: Maximum 3 per operation
- **Backoff Delays**: Exponential sequence: 1s, 2s, 4s
- **Total Timeouts**: Configuration errors (6 min), Network errors (2 min), File system errors (1 min)
- **Reset Conditions**: Successful completion, error category change, manual intervention, escalation, timeout

### Escalation Procedures

#### Supervised Mode
1. **Stop Current Task** immediately
2. **Document the Specific Conflict** with complete details
3. **Create Issue Document** in `.junie/ai_artifact/tmp/`
4. **Request Clarification** with context and attempted solutions
5. **Wait for AI Operator Response** before proceeding

#### Autonomous Mode
1. **Document the Specific Conflict** with complete details
2. **Create Issue Document** in `.junie/ai_artifact/tmp/`
3. **Notify the AI Operator** with context and analysis
4. **Continue Other Tasks** that don't require conflicted clarification

---

## ✅ TIERED VALIDATION SYSTEM

### Quick Validation (5-10 minutes) - 18 Critical Items
- Guidelines hierarchy reviewed
- Workflow mode confirmed  
- Specialized guidelines identified
- Error handling protocols followed
- Testing requirements met
- Definition of Done criteria met
- All artifacts properly named and located
- Test results documented
- Essential file naming patterns followed

### Standard Validation (15-25 minutes) - 56 Items (Recommended Default)
- All Quick Validation items
- Complete testing workflow validation (TDD/Integration/M-TDD)
- Comprehensive error handling validation
- All file naming patterns validated
- Version control procedures followed
- Specialized guidelines activation verified
- Artifact management compliance
- Documentation standards maintained

### Comprehensive Validation (45-60 minutes) - 108 Items
- All Standard Validation items
- A2G Performance Tracker execution
- A2G Consistency Validator execution
- Performance benchmarking and analysis
- Framework optimization recommendations
- Complete risk analysis and alternate path evaluation

### Validation Selection Guide
- **Quick**: Routine, low-risk tasks with time constraints
- **Standard**: Most regular tasks (recommended default)
- **Comprehensive**: High-risk, complex, or first-time implementations

---

## 📚 DOCUMENTATION STANDARDS

### General Writing Principles
- **"Explicit is better than implicit"** - Core documentation philosophy
- **Markdown Format**: Default for all plans, reports, analyses, summaries
- **Visual Elements**: Use emojis ✅ ❌ and tree structures for clarity
- **Executive Summary**: Required at beginning of reports and plans
- **Summary Conclusion**: Required at end of reports and plans

### A2G Guidelines Documentation (Implementation Files)
- **Avoid Temporal Information**: No "Recent Updates" or date-specific sections
- **Document Current State**: Focus on current functionality, not change history
- **Use VCS for Change Tracking**: Rely on version control for temporal information
- **Keep Critical Details**: Include information for future maintainers without temporal context

### A2G Artifacts Documentation (AI-Generated Files)
- **Include Temporal Information**: Since excluded from git tracking
- **Required Metadata**: Creation date/time, last update, session/task ID
- **Standard Format**:
  ```markdown
  **Created**: YYYY-MM-DD HH:MM:SS UTC
  **Last Updated**: YYYY-MM-DD HH:MM:SS UTC  
  **Task ID**: [identifier]
  ```

### Planning Documentation Requirements
- **Risk Analysis**: Execute comprehensive risk evaluation
- **Alternate Paths**: Consider multiple approaches
- **Critical Path**: Identify if applicable
- **PRO/CON Evaluation**: Assess advantages and disadvantages
- **Performance Measurement**: Define metrics appropriate for domain/task
- **Expected Outcome**: Define clear, measurable success criteria

---

## 🎯 VERSION CONTROL WORKFLOWS

### Conventional Commits Format
```
[type]: [short description] (max 72 chars)

[optional body with detailed explanation]
- Bullet point format
- Each line max 72 characters  
- Explain what and why, not how

[optional footer with issue references]
Issue ABC-123
```

### Commit Types
- `feat`: New feature implementation
- `fix`: Bug fix or error resolution
- `docs`: Documentation updates
- `style`: Code style/formatting changes
- `refactor`: Code restructuring without functionality change
- `test`: Test additions or modifications
- `chore`: Maintenance tasks and dependency updates

### Supervised Mode Workflow Summary
1. **Preparation**: Document all planned changes
2. **Implementation**: Make code changes in working directory
3. **Validation**: Run tests and document results
4. **Review Package**: Create comprehensive change summary
5. **AI Operator Handoff**: Present for review and approval
6. **Post-Approval**: AI operator executes git commands

---

## 🏗️ REPOSITORY STRUCTURE & TERMINOLOGY

### DNA Project Organization
- **`.junie/`**: AI agent related files and A2G framework
- **`src/`**: Repository source code with `src/bin/dna` as entrypoint
- **`tests/`**: Test files with bats unit-tests and integration tests
- **`utilities/`**: External libraries (N2ST, NBS, mock repository)
- **`documentation/`**: DNA application documentation

### Key Terminology
- **DNA**: Dockerized-NorLab project application
- **DN**: Dockerized-NorLab (image builder companion)
- **A2G-consumer-project**: Repository using A2G framework (this project)
- **AI Operator**: Human directing the AI agent
- **Code Owner**: Git repository authority with merge/pull request control
- **Super Project**: Parent project using A2G-consumer-project as dependency

---

## 📊 PERFORMANCE MEASUREMENT

### Available Performance Tools
Located in `.junie/ai_agent_guidelines/framework/performance_eval/`:

1. **A2G Performance Tracker** (`a2g_performance_tracker.py`)
   - Real-time performance measurement and automated testing
   - Guideline discovery timing and configuration validation
   - Documentation navigation performance assessment

2. **A2G Consistency Validator** (`a2g_consistency_validator.py`)
   - Terminology consistency validation across A2G documents
   - Internal link validation and broken link identification
   - Guideline hierarchy compliance verification

### Performance Metrics
- **Task Completion Success Rate**: Percentage completed without escalation
- **Efficiency Score**: Task completion time vs baseline
- **Framework Effectiveness**: Overall A2G framework performance rating
- **Escalation Rate**: Number of clarification requests per task
- **Code Coverage**: Percentage of code tested by test suite
- **Test Success Rate**: Percentage of tests that pass

---

## 🔄 AUTOMATIC GUIDELINE ACTIVATION

### File Extension Based
- `.py` files → `guidelines.python.md`
- `.sh`, `.bash` files → `guidelines.shell_script.md`
- `.md` files → `guidelines.markdown.md`

### Directory Context Based  
- Working in `utilities/norlab-shell-script-tools/` → `guidelines.n2st.md`
- Working with norlab-build-system → `guidelines.nbs.md`

### Task Context Based
- Documentation tasks → `guidelines.markdown.md`
- Testing tasks → All relevant specialized guidelines

### Multiple Guidelines Precedence
1. Most specific guideline takes precedence
2. In case of equal specificity, follow hierarchy order in config
3. General guidelines apply when no specialized guideline covers scenario

---

## 🎯 IMPLEMENTATION SUCCESS CRITERIA

### Definition of Done (DoD) for AI Agent Tasks
- ✅ All specifications implemented completely
- ✅ All conditions met without exception
- ✅ No bugs introduced in the process
- ✅ All tests executed successfully (green/passing)
- ✅ Comprehensive documentation completed
- ✅ Appropriate validation level completed
- ✅ All artifacts properly named and located
- ✅ Error handling protocols followed

### Quality Assurance Measures
- **Pre-task Validation**: Guidelines reviewed, workflow confirmed, environment prepared
- **During-task Monitoring**: Error handling active, testing requirements met, standards maintained
- **Post-task Validation**: DoD criteria verified, change documentation complete, handoff prepared

---

## Summary Conclusion

The A2G framework represents a comprehensive, mature system for AI agent operations within the Dockerized-NorLab project ecosystem. Its hierarchical structure, dual workflow modes, extensive testing methodologies, and robust error handling create a reliable foundation for complex development tasks.

**Critical Success Factors:**
1. **Strict Adherence to Hierarchy**: Guidelines priority must be respected without exception
2. **Workflow Mode Compliance**: Current supervised mode requires careful attention to git operations restrictions  
3. **Comprehensive Testing**: M-TDD workflow default ensures robust code quality
4. **Proactive Error Handling**: Categorization and retry cycles minimize disruption
5. **Consistent Documentation**: Standardized naming and structure maintain project coherence

**Framework Strengths:**
- 🎯 **Comprehensive Coverage**: All aspects of development lifecycle addressed
- ⚡ **Efficiency Focus**: Tiered validation system optimizes time investment
- 🔧 **Technology Agnostic**: Specialized guidelines cover all relevant technologies
- 📈 **Performance Oriented**: Built-in measurement and optimization tools
- 🚨 **Risk Managed**: Clear escalation procedures and timeframes

The framework's design emphasizes compliance, quality, and efficiency while providing the flexibility to handle diverse technical challenges within the DNA project's containerized robotic research workflow.

---

**Document Status**: ✅ Complete  
**Validation Level**: Standard (56 items)  
**Guidelines Covered**: 10+ comprehensive guideline documents  
**Framework Version**: Phase 3.1 Implementation
