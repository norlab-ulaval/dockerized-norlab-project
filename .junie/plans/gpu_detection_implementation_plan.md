# GPU Detection Implementation Plan

## Overview

This plan implements a PyTorch runtime-based GPU detection system for DNA that works across all supported architectures: linux/x86 (with/without GPU), L4T/arm64, and Darwin/arm64.

## Core Strategy

Instead of complex CUDA version matching, use PyTorch's built-in capability to test GPU compatibility at runtime. This approach:
- Directly validates what matters: can PyTorch actually use the GPU
- Handles CUDA version compatibility automatically
- Tests the complete GPU stack in one operation
- Works consistently across all architectures

## Implementation Components

### 1. GPU Detection Utility Function

Create `src/lib/core/utils/gpu_detection.bash`:

```bash
#!/bin/bash

# GPU detection utility for DNA
# Uses PyTorch runtime test to determine GPU compatibility

function dna::detect_gpu_compatibility() {
    local image_name="$1"
    local test_timeout="${2:-30}"
    local container_name="dna-gpu-test-$$"
    
    # Quick host-side checks first
    if [[ $(uname -s) == "Darwin" ]]; then
        n2st::print_msg "macOS detected - GPU services not supported"
        return 1
    fi
    
    # Check if nvidia-docker runtime is available
    if ! docker info 2>/dev/null | grep -q "nvidia"; then
        n2st::print_msg "NVIDIA Docker runtime not available"
        return 1
    fi
    
    # Test PyTorch CUDA compatibility in container
    n2st::print_msg "Testing PyTorch GPU compatibility..."
    
    local test_script="
import sys
import torch
try:
    if torch.cuda.is_available():
        device_count = torch.cuda.device_count()
        if device_count > 0:
            # Test actual tensor operations on GPU
            x = torch.randn(100, 100).cuda()
            y = torch.randn(100, 100).cuda()
            z = torch.matmul(x, y)
            print(f'GPU_COMPATIBLE:True:devices={device_count}:capability={torch.cuda.get_device_capability(0)}')
            sys.exit(0)
    print('GPU_COMPATIBLE:False:reason=cuda_unavailable')
    sys.exit(1)
except Exception as e:
    print(f'GPU_COMPATIBLE:False:reason=exception:{str(e)[:100]}')
    sys.exit(1)
"
    
    # Run test in container with timeout
    local test_result
    if test_result=$(timeout "${test_timeout}" docker run \
        --rm \
        --name "${container_name}" \
        --runtime nvidia \
        --env NVIDIA_VISIBLE_DEVICES=all \
        "${image_name}" \
        python3 -c "${test_script}" 2>/dev/null); then
        
        if echo "${test_result}" | grep -q "GPU_COMPATIBLE:True"; then
            local gpu_info
            gpu_info=$(echo "${test_result}" | sed 's/GPU_COMPATIBLE:True://')
            n2st::print_msg "GPU compatibility confirmed: ${gpu_info}"
            return 0
        fi
    fi
    
    local failure_reason
    failure_reason=$(echo "${test_result}" | grep "GPU_COMPATIBLE:False" | cut -d: -f3- || echo "test_failed")
    n2st::print_msg "GPU compatibility test failed: ${failure_reason}"
    return 1
}

function dna::select_gpu_service() {
    local base_service="$1"
    local image_name="$2"
    
    if dna::detect_gpu_compatibility "${image_name}"; then
        echo "${base_service}"
    else
        echo "${base_service}-no-gpu"
    fi
}
```

### 2. Enhanced PyTorch Test Script

Enhance `src/lib/template/src/dna_example/try_pytorch.py`:

```python
#!/usr/bin/env python3

def verify_gpu_compatibility_for_service_selection():
    """
    Lightweight GPU compatibility check for service selection.
    Returns exit code 0 if GPU is usable, 1 otherwise.
    """
    try:
        import torch
        
        if not torch.cuda.is_available():
            print("CUDA not available")
            return False
            
        device_count = torch.cuda.device_count()
        if device_count == 0:
            print("No CUDA devices found")
            return False
            
        # Test basic GPU operations
        device = torch.cuda.current_device()
        capability = torch.cuda.get_device_capability(device)
        
        # Quick tensor operation test
        x = torch.randn(10, 10, device='cuda')
        y = torch.matmul(x, x.t())
        
        print(f"GPU compatible - Device: {torch.cuda.get_device_name(device)}, "
              f"Capability: sm_{capability[0]}{capability[1]}, "
              f"CUDA: {torch.version.cuda}")
        return True
        
    except Exception as e:
        print(f"GPU compatibility check failed: {e}")
        return False

if __name__ == "__main__":
    import sys
    success = verify_gpu_compatibility_for_service_selection()
    sys.exit(0 if success else 1)
```

### 3. Updated Service Selection in run.ci_tests.bash

Replace lines 46-51 in `src/lib/core/execute/run.ci_tests.bash`:

```bash
# ....GPU Service Selection Logic....................................................................
source "${DNA_LIB_PATH}/core/utils/gpu_detection.bash"

# Determine which service to use based on GPU compatibility
gpu_image="${DN_PROJECT_HUB:?err}/${DN_PROJECT_IMAGE_NAME:?err}-ci-tests:${PROJECT_TAG:?err}"
the_service=$(dna::select_gpu_service "project-ci-tests" "${gpu_image}")

if [[ "${the_service}" == "project-ci-tests-no-gpu" ]]; then
    n2st::print_msg_warning "Using no-GPU service due to incompatibility or unavailability"
else
    n2st::print_msg "Using GPU-enabled service: ${the_service}"
fi
```

### 4. Service Selection for SLURM

Create enhanced slurm GPU detection in `src/lib/core/execute/run.slurm.bash`:

```bash
function dna::select_slurm_service() {
    local slurm_image="${DN_PROJECT_HUB:?err}/${DN_PROJECT_IMAGE_NAME:?err}-slurm:${PROJECT_TAG:?err}"
    
    # Check if running in SLURM environment with GPU allocation
    if [[ -n "${CUDA_VISIBLE_DEVICES:-}" ]] && [[ "${CUDA_VISIBLE_DEVICES}" != "" ]]; then
        # SLURM has allocated GPUs, test compatibility
        source "${DNA_LIB_PATH}/core/utils/gpu_detection.bash"
        if dna::detect_gpu_compatibility "${slurm_image}"; then
            echo "project-slurm"
            return 0
        fi
    fi
    
    echo "project-slurm-no-gpu"
}
```

### 5. Architecture-Specific Handling

Update `src/lib/core/execute/up_and_attach.bash` around line 154:

```bash
# ....Device specific config.....................................................................
n2st::set_which_architecture_and_os
n2st::print_msg "Current os/architecture: ${IMAGE_ARCH_AND_OS:?err}"

# GPU service selection logic
if [[ ${IMAGE_ARCH_AND_OS:?err} == 'l4t/arm64' ]] || [[ $IMAGE_ARCH_AND_OS == 'linux/x86' ]]; then
    
    if [[ ${IMAGE_ARCH_AND_OS:?err} == 'l4t/arm64' ]]; then
        the_compose_file=docker-compose.run.jetson.yaml
        # Jetson devices typically have integrated GPU
        source "${DNA_LIB_PATH}/core/utils/gpu_detection.bash"
        
    elif [[ $IMAGE_ARCH_AND_OS == 'linux/x86' ]]; then
        the_compose_file=docker-compose.run.linux-x86.yaml
        # x86 systems may or may not have compatible GPU
        source "${DNA_LIB_PATH}/core/utils/gpu_detection.bash"
    fi
    
    # Test GPU compatibility for interactive services if needed
    if [[ "${the_service}" == "project-develop" ]] || [[ "${the_service}" == "project-deploy" ]]; then
        # Check if GPU variant exists and test compatibility
        local gpu_image="${DN_PROJECT_HUB:?err}/${DN_PROJECT_IMAGE_NAME:?err}-${the_service_user_name}:${PROJECT_TAG:?err}"
        # Only test if GPU variant is explicitly requested or available
    fi

elif [[ $IMAGE_ARCH_AND_OS == 'darwin/arm64' ]]; then
    the_compose_file=docker-compose.run.darwin.yaml
    # macOS doesn't support NVIDIA GPU containers
    
elif [[ $IMAGE_ARCH_AND_OS == 'linux/arm64' ]]; then
    n2st::print_msg_error_and_exit "Support for current host os/aarch ${MSG_DIMMED_FORMAT}linux/arm64${MSG_END_FORMAT} not implemented yet!"
fi
```

## Testing Strategy

### Test Scenarios to Validate

1. **Linux x86 with compatible GPU**
   - Should select GPU services
   - PyTorch should successfully use CUDA

2. **Linux x86 without GPU or incompatible GPU**
   - Should fall back to no-GPU services
   - Should handle gracefully

3. **L4T/ARM64 (Jetson)**
   - Should detect integrated GPU capabilities
   - Handle Jetson-specific CUDA versions

4. **Darwin/ARM64 (macOS)**
   - Should always use non-GPU services
   - No GPU detection attempted

5. **Container compatibility scenarios**
   - Host CUDA 11.8 with container CUDA 12.x
   - PyTorch with unsupported GPU compute capability
   - Missing NVIDIA Docker runtime

### Example Test Script

```bash
#!/bin/bash
# Test GPU detection across scenarios

function test_gpu_detection() {
    local test_image="$1"
    local expected_service="$2"
    local description="$3"
    
    echo "Testing: ${description}"
    source "${DNA_LIB_PATH}/core/utils/gpu_detection.bash"
    
    local selected_service
    selected_service=$(dna::select_gpu_service "project-ci-tests" "${test_image}")
    
    if [[ "${selected_service}" == "${expected_service}" ]]; then
        echo "✓ PASS: Selected ${selected_service}"
    else
        echo "✗ FAIL: Expected ${expected_service}, got ${selected_service}"
    fi
}

# Run tests
test_gpu_detection "norlab/test:cuda11" "project-ci-tests" "Compatible GPU setup"
test_gpu_detection "norlab/test:cpu-only" "project-ci-tests-no-gpu" "CPU-only image"
```

## Benefits of This Approach

1. **Simplicity**: Single test determines GPU compatibility
2. **Reliability**: Tests actual runtime capability, not version matching
3. **Cross-platform**: Works consistently across all supported architectures  
4. **Maintainable**: Centralizes GPU detection logic in one utility
5. **User-friendly**: Clear fallback behavior with informative messages
6. **Future-proof**: Adapts automatically to new CUDA/PyTorch versions

## Integration Points

- `src/lib/core/execute/run.ci_tests.bash`: CI test service selection
- `src/lib/core/execute/run.slurm.bash`: SLURM job service selection  
- `src/lib/core/execute/up_and_attach.bash`: Interactive service handling
- All scripts that use docker compose with GPU services

This plan addresses all requirements from the issue while providing a robust, maintainable solution that works across DNA's supported platforms.
