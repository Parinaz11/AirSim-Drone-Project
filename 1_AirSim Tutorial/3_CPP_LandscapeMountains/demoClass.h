
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "demoClass.generated.h"

UCLASS()
class MYTESTPROJECT_API AdemoClass : public AActor
{
    GENERATED_BODY()

public:
    AdemoClass();

protected:
    virtual void BeginPlay() override;
};
